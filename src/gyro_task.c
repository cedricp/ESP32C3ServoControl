#include "gyro_task.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "filter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "utils.h"
#include "config.h"

#define MPU_ADDR        0x68
#define I2C_FREQ_HZ     400000

#define REG_PWR_MGMT_1  0x6B
#define REG_GYRO_CONFIG 0x1B
#define REG_CONFIG      0x1A
#define REG_SMPLRT_DIV  0x19
#define REG_GYRO_XOUT_H 0x43
#define REG_INT_ENABLE  0x38
#define REG_INT_CFG     0x37
#define REG_ACC_CONFIG2 0x1D

#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B

#define I2C_TIMEOUT_MS 5

#define GYRO_KD_CUTOFF_FREQ 50.0f

#define MPU6500_TEMP_INV_SENSITIVITY (1.0f / 333.87f)

#define GYRO_CAL_SAMPLES      500
#define GYRO_MOVE_THRESHOLD   150 
#define GYRO_MAX_RETRIES      10

#ifdef  GYRO_1KHZ
#define GYRO_DT 0.001f // 1ms
#define MPU_SR_DIV 0
#else
#define GYRO_DT 0.002f // 2ms
#define MPU_SR_DIV 1
#endif

#define HEARTBEAT last_heartbeat = xTaskGetTickCount();

static i2c_master_bus_handle_t i2c_mpu_bus_handle = NULL;
static i2c_master_dev_handle_t i2c_mpu_dev_handle = NULL;
static SemaphoreHandle_t g_gyro_mutex = NULL;
static TaskHandle_t gyro_task_handle = NULL;
extern TaskHandle_t servo_task_handle;

static volatile TickType_t last_heartbeat = 0;

typedef struct
{
    int32_t rot_x, rot_y, rot_z; // deg/s
    int32_t ax, ay, az;          // m/s^2
    int16_t temp;                // °C
    char    valid;
} gyro_t;

gyro_data_t g_gyro_data;
int16_t g_gyro_offsets[3] = {0, 0, 0}; // GX, GY, GZ

static const float GYRO_SCALE     = 1.0f / 65.5f; // LSB/(deg/s) pour ±500dps, cf datasheet
static const float ACCEL_SCALE_8G = 1.0f / 4096.0f;

// cutoff could be tuned for latency issue (less induces more lag)
static filter_pt1 filterGyroRoll_kd;
static filter_pt1 filterGyroPitch_kd;
static filter_pt1 filterGyroYaw_kd;

extern struct system_data_t sysdata;

static void mpu_i2c_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_mpu_bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length         = I2C_ADDR_BIT_LEN_7,
        .device_address          = MPU_ADDR,
        .scl_speed_hz            = I2C_FREQ_HZ,
        .scl_wait_us             = 1000,
        .flags.disable_ack_check = false
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_mpu_bus_handle, &dev_cfg, &i2c_mpu_dev_handle));
}

static inline esp_err_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    esp_err_t err = i2c_master_transmit(i2c_mpu_dev_handle, buf, 2, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
    return err;
}

static void mpu_configure(void)
{
    mpu_write_reg(REG_PWR_MGMT_1, 0x00);
    vTaskDelay(pdMS_TO_TICKS(100));
    mpu_write_reg(REG_PWR_MGMT_1, 0x80);        // Reset MPU
    vTaskDelay(pdMS_TO_TICKS(100));
    mpu_write_reg(REG_PWR_MGMT_1, 0x01);        // sort du sleep, clock source = gyro X (plus stable que interne)
    vTaskDelay(pdMS_TO_TICKS(50));

    mpu_write_reg(REG_GYRO_CONFIG, 0x08);       // ±500 deg/s (FS_SEL = 1)
    mpu_write_reg(REG_CONFIG, 0x03);            // DLPF_CFG=3 (Gyro/Accel: ~41Hz, coupe bien avant Nyquist 125Hz)
    mpu_write_reg(REG_SMPLRT_DIV, MPU_SR_DIV);  // Sample rate de sortie = 1kHz / (1+1) = 500Hz ou 1 / (1+0) = 1KHz
    mpu_write_reg(REG_INT_CFG, 0x10);           // Interrupt on data ready
    mpu_write_reg(REG_INT_ENABLE, 0x01);        // Enable interrupts
    mpu_write_reg(REG_ACCEL_CONFIG, 0x10);      // 8g full scale range
    mpu_write_reg(REG_ACC_CONFIG2, 0x03);       // DLPF_CFG=3 (Gyro/Accel: ~41Hz, coupe bien avant Nyquist 125Hz)
}

IRAM_ATTR static esp_err_t mpu_read_gyro(gyro_t *out, const int16_t *offsets)
{
    uint8_t buffer[14];
    uint8_t reg = REG_ACCEL_XOUT_H;

    // Transaction I2C unique : Écriture de l'adresse du registre puis lecture en rafale (burst)
    esp_err_t ret = i2c_master_transmit_receive(i2c_mpu_dev_handle,
                     &reg, 1, buffer, sizeof(buffer), I2C_TIMEOUT_MS);

    if (ret != ESP_OK)
    {
        return ret;
    }
    int16_t gx = (int16_t)(buffer[8] << 8) | buffer[9];
    int16_t gy = (int16_t)(buffer[10] << 8) | buffer[11];
    int16_t gz = (int16_t)(buffer[12] << 8) | buffer[13];

    if (offsets != NULL)
    {
        out->rot_x = gx - offsets[0];
        out->rot_y = gy - offsets[1];
        out->rot_z = gz - offsets[2];
    }
    else
    {
        out->rot_x = gx;
        out->rot_y = gy;
        out->rot_z = gz;
    }

    out->ax = (int16_t)(buffer[0] << 8) | buffer[1];
    out->ay = (int16_t)(buffer[2] << 8) | buffer[3];
    out->az = (int16_t)(buffer[4] << 8) | buffer[5];
    
    int16_t raw_temp = (int16_t)(buffer[6] << 8) | buffer[7];
    out->temp = raw_temp;

    return ESP_OK;
}

IRAM_ATTR void get_gyro_data(gyro_data_t *data)
{
    if (xSemaphoreTake(g_gyro_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        *data = g_gyro_data;
        xSemaphoreGive(g_gyro_mutex);
        return;
    }
    data->valid = false;
}

static bool mpu_calibrate_gyro(int16_t *gyro_offsets)
{
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    int valid_samples = 0;
    int retries = 0;
    bool has_prev = false;
    gyro_data_t gyro_data = {0};
    gyro_data_t prev_data = {0};
    sysdata.gyro_calibrated = 0;

    ESP_LOGI("MPU", "Gyro calibration... Do not move the model.");

    while (valid_samples < GYRO_CAL_SAMPLES)
    {
        get_gyro_data(&gyro_data);
        if (!gyro_data.valid)
        {
            ESP_LOGW("MPU", "Failed to read gyro data during calibration.");
            vTaskDelay(pdMS_TO_TICKS(10));
            HEARTBEAT
            continue;
        }
        if (has_prev)
        {
            int32_t dx = abs((int32_t)gyro_data.raw_rx - (int32_t)prev_data.raw_rx);
            int32_t dy = abs((int32_t)gyro_data.raw_ry - (int32_t)prev_data.raw_ry);
            int32_t dz = abs((int32_t)gyro_data.raw_rz - (int32_t)prev_data.raw_rz);

            if (dx > GYRO_MOVE_THRESHOLD || dy > GYRO_MOVE_THRESHOLD || dz > GYRO_MOVE_THRESHOLD)
            {
                retries++;
                ESP_LOGW("MPU", "Move detected (dx=%ld, dy=%ld, dz=%ld) -> res (%d/%d)",
                            (long)dx, (long)dy, (long)dz, retries, GYRO_MAX_RETRIES);

                sum_x = 0;
                sum_y = 0;
                sum_z = 0;
                valid_samples = 0;
                has_prev = false;

                if (retries >= GYRO_MAX_RETRIES)
                {
                    ESP_LOGE("MPU", "Too many moves during calibration, aborting.");
                    return false;
                }
                HEARTBEAT
                vTaskDelay(pdMS_TO_TICKS(50)); 
                HEARTBEAT
                continue;
            }
        }

        sum_x += (int32_t)gyro_data.raw_rx;
        sum_y += (int32_t)gyro_data.raw_ry;
        sum_z += (int32_t)gyro_data.raw_rz;
        prev_data = gyro_data;
        has_prev = true;
        valid_samples++;

        HEARTBEAT
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (valid_samples > 100)
    {
        gyro_offsets[0] = (int16_t)(sum_x / valid_samples);
        gyro_offsets[1] = (int16_t)(sum_y / valid_samples);
        gyro_offsets[2] = (int16_t)(sum_z / valid_samples);
        ESP_LOGI("MPU", "Calculated offsets (%d samples) -> GX: %d, GY: %d, GZ: %d",
                 valid_samples, gyro_offsets[0], gyro_offsets[1], gyro_offsets[2]);
    } else {
        ESP_LOGE("MPU", "Not enough valid samples for calibration (%d/%d)", valid_samples, GYRO_CAL_SAMPLES);
        return false;
    }

    sysdata.gyro_calibrated = 1;
    return true;
}

// Routine d'interruption (ISR) déclenchée par le MPU6500
static void IRAM_ATTR mpu_drdy_isr_handler(void *arg)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (gyro_task_handle != NULL)
    {
        // Fast send notification to the gyro task to process the data
        vTaskNotifyGiveFromISR(gyro_task_handle, &xHigherPriorityTaskWoken);
    }

    // Force a context switch if the gyro task has a higher priority than the current task
    if (xHigherPriorityTaskWoken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}

static void init_mpu_interrupt(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask   = (1ULL << I2C_INT_PIN),
        .mode           = GPIO_MODE_INPUT,
        .pull_up_en     = GPIO_PULLUP_DISABLE,
        .pull_down_en   = GPIO_PULLDOWN_ENABLE,
        .intr_type      = GPIO_INTR_POSEDGE,
    };
    gpio_config(&io_conf);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(I2C_INT_PIN, mpu_drdy_isr_handler, NULL);
}

void gyro_calib(void)
{
    mpu_calibrate_gyro(g_gyro_offsets);
}

void gyro_init()
{
    g_gyro_mutex = xSemaphoreCreateMutex();

    // Use GPIO pin 4 to power the MPU6500 so it can be reset in case of I2C bus lockup
    // Very paranoid scenario, but hey, we don't want to crash !
    gpio_config_t io_conf = {
        .pin_bit_mask   = (1ULL << I2C_POWER_PIN),
        .mode           = GPIO_MODE_OUTPUT,
        .pull_up_en     = GPIO_PULLUP_DISABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,
    };

    gpio_config(&io_conf);
}

void gyro_control_task(void *pvParameters)
{
    sysdata.gyrotask_launched = 0;
    HEARTBEAT
    float clean_roll_rate = 0.0f, clean_pitch_rate = 0.0f, clean_yaw_rate = 0.0f;
    float clean_roll_rate_low = 0.0f, clean_pitch_rate_low = 0.0f, clean_yaw_rate_low = 0.0f;
    int32_t  raw_rx = 0, raw_ry = 0, raw_rz = 0;
    float clean_ax = 0.0f, clean_ay = 0.0f, clean_az = 0.0f;

    gyro_t gyro_data;
    gyro_data.ax = 0.0f;
    gyro_data.ay = 0.0f;
    gyro_data.az = 0.0f;

    init_pt1_filter(&filterGyroRoll_kd,  GYRO_KD_CUTOFF_FREQ, GYRO_DT);
    init_pt1_filter(&filterGyroPitch_kd, GYRO_KD_CUTOFF_FREQ, GYRO_DT);
    init_pt1_filter(&filterGyroYaw_kd,   GYRO_KD_CUTOFF_FREQ, GYRO_DT);

    // Check I2C bus and recover if needed
    check_i2c(I2C_SDA_PIN, I2C_SCL_PIN);
    HEARTBEAT
    vTaskDelay(pdMS_TO_TICKS(50));
    HEARTBEAT

    mpu_i2c_init();
    mpu_configure();
    init_mpu_interrupt();
    HEARTBEAT

    while (1)
    {
        // Blocking wait for notification from ISR
        uint32_t ul_notification_value = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        if (ul_notification_value > 0)
        {
            // DRDY Interrup ! Direct read and process the data
            bool valid = false;
            if (mpu_read_gyro(&gyro_data, g_gyro_offsets) == ESP_OK)
            {
                raw_rx = gyro_data.rot_x;
                raw_ry = gyro_data.rot_y;
                raw_rz = gyro_data.rot_z;

                clean_roll_rate  = gyro_data.rot_x * GYRO_SCALE;
                clean_pitch_rate = gyro_data.rot_y * GYRO_SCALE;
                clean_yaw_rate   = gyro_data.rot_z * GYRO_SCALE;

                clean_ax = gyro_data.ax * ACCEL_SCALE_8G;
                clean_ay = gyro_data.ay * ACCEL_SCALE_8G;
                clean_az = gyro_data.az * ACCEL_SCALE_8G;

                clean_roll_rate_low  = apply_pt1_filter(&filterGyroRoll_kd, clean_roll_rate);
                clean_pitch_rate_low = apply_pt1_filter(&filterGyroPitch_kd, clean_pitch_rate);
                clean_yaw_rate_low   = apply_pt1_filter(&filterGyroYaw_kd, clean_yaw_rate);

                valid = true;
                HEARTBEAT
            } 

            gyro_data_t local_gyro_data;

            local_gyro_data.rot_x     = sysdata.invert_accel[0] ? -clean_roll_rate : clean_roll_rate;
            local_gyro_data.rot_x_low = sysdata.invert_accel[0] ? -clean_roll_rate_low : clean_roll_rate_low;
            local_gyro_data.raw_rx    = raw_rx;
            local_gyro_data.ax        = sysdata.invert_accel[0] ? -clean_ax : clean_ax;

            local_gyro_data.rot_y     = sysdata.invert_accel[1] ? -clean_pitch_rate : clean_pitch_rate;
            local_gyro_data.rot_y_low = sysdata.invert_accel[1] ? -clean_pitch_rate_low : clean_pitch_rate_low;
            local_gyro_data.raw_ry    = raw_ry;
            local_gyro_data.ay        = sysdata.invert_accel[1] ? -clean_ay : clean_ay;

            local_gyro_data.rot_z     = sysdata.invert_accel[2] ? -clean_yaw_rate : clean_yaw_rate;
            local_gyro_data.rot_z_low = sysdata.invert_accel[2] ? -clean_yaw_rate_low : clean_yaw_rate_low;
            local_gyro_data.raw_rz    = raw_rz;
            local_gyro_data.az        = sysdata.invert_accel[2] ? -clean_az : clean_az;

            local_gyro_data.temp      = (((float)gyro_data.temp * MPU6500_TEMP_INV_SENSITIVITY) + 21.0f) * 10.0f; // Convert to °C * 10

            local_gyro_data.valid     = valid;

            if (xSemaphoreTake(g_gyro_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                g_gyro_data = local_gyro_data;
                xSemaphoreGive(g_gyro_mutex);
            }

            xTaskNotify(servo_task_handle, EVENT_GYRO_VALID, eSetBits);
            sysdata.gyrotask_launched = 1;
        }
    }
}

void mpu_off()
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << I2C_SCL_PIN) | (1ULL << I2C_SDA_PIN),
        .mode           = GPIO_MODE_OUTPUT,
        .pull_up_en     = GPIO_PULLUP_DISABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,
    };

    if (i2c_mpu_bus_handle != NULL){
        i2c_del_master_bus(i2c_mpu_bus_handle);
        i2c_mpu_bus_handle = NULL;
    }

    gpio_config(&io_conf);

    gpio_set_level(I2C_SCL_PIN, 0);
    gpio_set_level(I2C_SDA_PIN, 0);
    gpio_set_level(I2C_POWER_PIN, 0);
}

static void mpu_on()
{
    gpio_set_level(I2C_POWER_PIN, 1);
}

void gyro_supervisor_task(void *pvParameters) {
    HEARTBEAT
    mpu_on();
    
    xTaskCreate(gyro_control_task, "gyro", 4096, NULL, 20, &gyro_task_handle);

    while (sysdata.gyrotask_launched == 0) {
        // Wait for the gyro task to start and process data
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    gyro_calib();

    while(1) {
        vTaskDelay(pdMS_TO_TICKS(400));
        if ((xTaskGetTickCount() - last_heartbeat) > pdMS_TO_TICKS(100)) {
            ESP_LOGW("GYRO_SV", "I2C bus stall detected, restarting....");

            vTaskDelete(gyro_task_handle);

            mpu_off();
            vTaskDelay(pdMS_TO_TICKS(500));
            mpu_on();
            
            // I2C bus restarted and gyro reset, can continue gracefully
            xTaskCreate(gyro_control_task, "gyro", 4096, NULL, 20, &gyro_task_handle);
        }
    }
}