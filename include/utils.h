#pragma once

#include <stdint.h>
#include <math.h>
#include "esp_timer.h"
#include "esp_err.h"
#include "config.h"
#include "pid.h"

#define DEG_TO_RAD (M_PI / 180.0f)
#define RAD_TO_DEG (180.0f / M_PI)

inline float __attribute__((always_inline)) deg_to_rad(float degrees)
{
    return degrees * DEG_TO_RAD;
}

inline float __attribute__((always_inline)) rad_to_deg(float radians)
{
    return radians * RAD_TO_DEG;
}

#define LEDC_FREQUENCY_HZ 50
#define LEDC_PERIOD_US (1000000 / LEDC_FREQUENCY_HZ) // 20000 us

extern const uint8_t crc8_0x07_tab[256];
extern const uint8_t crc8_0xd5_tab[256];

typedef enum
{
    FLIGHTMODE_FREE  = 0,
    FLIGHTMODE_STAB  = 1,
    FLIGHTMODE_LEVEL = 2
} flightmode_t;

typedef enum
{
    DEFAULT_CHANNEL_AILERON,
    DEFAULT_CHANNEL_ELEVATOR,
    DEFAULT_CHANNEL_THROTTLE,
    DEFAULT_CHANNEL_RUDDER,
    DEFAULT_CHANNEL_ARM,
    DEFAULT_CHANNEL_KP_GAIN,
    DEFAULT_CHANNEL_FLIGHTMODE,
    DEFAULT_CHANNEL_KD_GAIN,
    DEFAULT_CHANNEL_INSTANT_TRIM
} channels_t;

typedef enum {
    MOTOR_STATE_NORMAL,
    MOTOR_STATE_EMERGENCY_CUT,
    MOTOR_STATE_WAIT_THROTTLE_ZERO
} motor_safety_state_t;

typedef enum
{
  BATTERY_3S,
  BATTERY_4S,
  BATTERY_UNKNOWN
} battery_type_t;


typedef struct
{
    uint16_t us_values[NUM_CRSF_CHANNELS];
    float    norm_values[NUM_CRSF_CHANNELS];
    char     valid;
} servo_data_t;

typedef struct {
    int64_t start_us;
} chrono_t;

struct system_data_t {
    PID_Config_t pid_roll;
    PID_Config_t pid_pitch;
    PID_Config_t pid_yaw;

    const int   servo_gpios[NUM_PWM_OUPUTS];
    float       attitude_correction_rp[2];
    uint16_t    motor_magnets_count;
    uint8_t     crash_reasons[4];
    attitude_t  attitude;
    int         master_kp_gain_channel;
    int         master_kd_gain_channel;
    int         instant_trim_channel;
    int         flightmode_channel;
    int         flightmode;
    int         ouput_mapping[NUM_PWM_OUPUTS];
    uint32_t    failsafe_us[NUM_PWM_OUPUTS];
    bool        invert_channel[NUM_PWM_OUPUTS];
    bool        invert_accel[3];
    bool        elrs_armed;
    bool        elrs_data_valid;
    float       crash_g_threshold;
    float       level_mode_gain;
    float       tpa_value;
    bool        use_esc_temp;
    volatile uint32_t esc_temperature;
    volatile int16_t  gyro_temperature;
    volatile int32_t gyro_calibrated;
    volatile int32_t gyrotask_launched;
};

static inline void chrono_start(chrono_t *c) {
    c->start_us = esp_timer_get_time();
}

static inline int64_t chrono_elapsed_us(const chrono_t *c) {
    return esp_timer_get_time() - c->start_us;
}

static inline int64_t chrono_elapsed_ms(const chrono_t *c) {
    return (esp_timer_get_time() - c->start_us) / 1000;
}

static inline uint8_t __attribute__((always_inline)) calculate_crc8_kiss(const uint8_t *ptr, uint8_t len) {
    uint8_t crc = 0;
    while (len--) {
        crc = crc8_0x07_tab[crc ^ *ptr++];
    }
    return crc;
}

static inline uint8_t __attribute__((always_inline)) calculate_crc8_crsf(const uint8_t * ptr, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i=0; i<len; i++)
        crc = crc8_0xd5_tab[crc ^ *ptr++];
    return crc;
}

inline float __attribute__((always_inline)) fast_fabsf(float x)
{
    union
    {
        float f;
        uint32_t i;
    } conv = {x};
    conv.i &= 0x7FFFFFFF; // Force sign bit to 0
    return conv.f;
}

inline float __attribute__((always_inline)) fast_atan2f(float y, float x)
{
    if (x == 0.0f && y == 0.0f)
        return 0.0f;

    union
    {
        float f;
        uint32_t i;
    } u = {y};
    u.i &= 0x7FFFFFFF;
    float abs_y = u.f + 1e-10f;

    float r, angle;
    if (x >= 0.0f)
    {
        r = (x - abs_y) / (x + abs_y);
        angle = 0.1963f * r * r * r - 0.9817f * r + 0.78539816f; // PI/4
    }
    else
    {
        r = (x + abs_y) / (abs_y - x);
        angle = 0.1963f * r * r * r - 0.9817f * r + 2.35619449f; // 3*PI/4
    }

    return (y < 0.0f) ? -angle : angle;
}

inline float __attribute__((always_inline)) constrain_angle_deg(float angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle < -180.0f)
        angle += 360.0f;
    return angle;
}

inline float __attribute__((always_inline)) fast_sqrtf(float x)
{
    if (x <= 0.0f)
        return 0.0f;

    union
    {
        float f;
        int32_t i;
    } conv = {x};

    conv.i = 0x1fbd1df5 + (conv.i >> 1);
    conv.f = 0.5f * (conv.f + x / conv.f);

    return conv.f;
}

inline float __attribute__((always_inline)) fast_inv_sqrtf(float x)
{
    float halfx = 0.5f * x;
    union
    {
        float f;
        uint32_t i;
    } conv = {x};
    conv.i = 0x5f3759df - (conv.i >> 1);
    conv.f = conv.f * (1.5f - (halfx * conv.f * conv.f));
    return conv.f;
}

inline float __attribute__((always_inline)) fast_asinf(float x)
{
    float abs_x = fast_fabsf(x);

    if (abs_x >= 1.0f)
    {
        return (x > 0.0f) ? 1.57079632679f : -1.57079632679f;
    }

    float poly = -0.0187293f;
    poly = poly * abs_x + 0.0742610f;
    poly = poly * abs_x - 0.2121144f;
    poly = poly * abs_x + 1.5707288f;

    float res = 1.57079632679f - fast_sqrtf(1.0f - abs_x) * poly;

    return (x < 0.0f) ? -res : res;
}

// parabolic sine approximation
inline float __attribute__((always_inline)) fast_sinf(float x)
{
    // Wrap angle to [-PI, PI]
    if (x > M_PI)  x -= 2.0f * M_PI;
    if (x < -M_PI) x += 2.0f * M_PI;

    const float B = 4.0f / M_PI;
    const float C = -4.0f / (M_PI * M_PI);

    float y = B * x + C * x * ((x < 0.0f) ? -x : x);

    const float P = 0.225f;
    return P * (y * ((y < 0.0f) ? -y : y) - y) + y;
}

inline float __attribute__((always_inline)) fast_cosf(float x) {
    // Convert cos(x) = sin(x + PI/2)
    return fast_sinf(x + (M_PI / 2.0f));
}

inline float __attribute__((always_inline)) clampf(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

inline uint16_t __attribute__((always_inline)) clampui(uint16_t value, uint16_t min, uint16_t max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

inline int16_t __attribute__((always_inline)) clampi(int16_t value, int16_t min, int16_t max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

inline uint16_t __attribute__((always_inline)) map_to_pwm(float x)
{
    return (uint16_t)(x * 500.0f + 1500.0f);
}

const char *reset_reason_to_str(uint8_t reason);
void check_i2c(int gpio_sda, int gpio_scl);

esp_err_t nvs_save_struct(const char *key, const void *data, size_t size);
esp_err_t nvs_load_struct(const char *key, void *data, size_t size);

uint8_t get_battery_percentage(battery_type_t battery_type, uint32_t voltage_main);
battery_type_t identify_battery_type(uint32_t voltage_main);
