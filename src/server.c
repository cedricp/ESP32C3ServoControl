#include "server.h"
#include "esp_http_server.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "cJSON.h"
#include <string.h>
#include <esp_log.h>
#include "captdns.h"
#include "gyro_task.h"
#include "pid.h"
#include "pid.html.h"
#include "output.html.h"
#include "utils.h"
#include "crsf_task.h"

static httpd_handle_t g_server_handle = NULL;
static dns_server_handle_t dns_server_handle = NULL;
static esp_netif_t *esp_netif_handle = NULL;

extern struct system_data_t sysdata;

extern void gyro_calib(void);
extern void init_pid_factory(void);
extern void init_pwm_factory(void);
extern void save_pid_config(void);
extern void load_pid_config(void);
extern void erase_nvs(void);
extern void save_pwm_config(void);
extern void reset_crash(void);
extern void calibrate_roll(void);
extern void calibrate_pitch(void);

static void dhcp_set_captiveportal_url(void)
{
    // get the IP of the access point to redirect to
    esp_netif_ip_info_t ip_info;
    esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_AP_DEF"), &ip_info);

    char ip_addr[16];
    inet_ntoa_r(ip_info.ip.addr, ip_addr, 16);

    // turn the IP into a URI
    char *captiveportal_uri = (char *)malloc(32 * sizeof(char));
    assert(captiveportal_uri && "Failed to allocate captiveportal_uri");
    strcpy(captiveportal_uri, "http://");
    strcat(captiveportal_uri, ip_addr);

    // get a handle to configure DHCP with
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");

    // set the DHCP option 114
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_stop(netif));
    ESP_ERROR_CHECK(esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET, ESP_NETIF_CAPTIVEPORTAL_URI, captiveportal_uri, strlen(captiveportal_uri)));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_start(netif));
    free(captiveportal_uri);
}

// Handler de réception du POST /api/config
esp_err_t config_post_handler(httpd_req_t *req)
{
    char buf[512];
    int ret, remaining = req->content_len;

    if (remaining >= sizeof(buf))
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Payload too large");
        return ESP_FAIL;
    }

    if ((ret = httpd_req_recv(req, buf, remaining)) <= 0)
    {
        return ESP_FAIL;
    }
    buf[ret] = '\0'; // Fin de chaîne JSON

    // Parsing du JSON avec cJSON
    cJSON *json = cJSON_Parse(buf);
    if (json == NULL)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid JSON");
        return ESP_FAIL;
    }

    // // Roll
    cJSON *item = cJSON_GetObjectItem(json, "roll_kp");
    if (item)
        sysdata.pid_roll.Kp = item->valuedouble;
    item = cJSON_GetObjectItem(json, "roll_kd");
    if (item)
        sysdata.pid_roll.Kd = item->valuedouble / 100.0;
    item = cJSON_GetObjectItem(json, "roll_rate");
    if (item)
        sysdata.pid_roll.max_rate_degs = item->valuedouble;

    // Pitch
    item = cJSON_GetObjectItem(json, "pitch_kp");
    if (item)
        sysdata.pid_pitch.Kp = item->valuedouble;
    item = cJSON_GetObjectItem(json, "pitch_kd");
    if (item)
        sysdata.pid_pitch.Kd = item->valuedouble / 100.0;
    item = cJSON_GetObjectItem(json, "pitch_rate");
    if (item)
        sysdata.pid_pitch.max_rate_degs = item->valuedouble;

    // Yaw
    item = cJSON_GetObjectItem(json, "yaw_kp");
    if (item)
        sysdata.pid_yaw.Kp = item->valuedouble;
    item = cJSON_GetObjectItem(json, "yaw_kd");
    if (item)
        sysdata.pid_yaw.Kd = item->valuedouble / 100.0;
    item = cJSON_GetObjectItem(json, "yaw_rate");
    if (item)
        sysdata.pid_yaw.max_rate_degs = item->valuedouble;

    item = cJSON_GetObjectItem(json, "master_kp_gain");
    if (item)
        sysdata.master_kp_gain_channel = item->valueint;

    item = cJSON_GetObjectItem(json, "master_kd_gain");
    if (item)
        sysdata.master_kd_gain_channel = item->valueint;

    item = cJSON_GetObjectItem(json, "instant_trim_channel");
    if (item)
        sysdata.instant_trim_channel = item->valueint;

    item = cJSON_GetObjectItem(json, "flightmode_channel");
    if (item)
        sysdata.flightmode_channel = item->valueint;

    item = cJSON_GetObjectItem(json, "invertax");
    if (item)
        sysdata.invert_accel[0] = item->valueint;

    item = cJSON_GetObjectItem(json, "invertay");
    if (item)
        sysdata.invert_accel[1] = item->valueint;

    item = cJSON_GetObjectItem(json, "invertaz");
    if (item)
        sysdata.invert_accel[2] = item->valueint;

    item = cJSON_GetObjectItem(json, "crash_threshold");
    if (item){
        if (item->valuedouble < 0.0f)
            sysdata.crash_g_threshold = -1.f;
        else
            sysdata.crash_g_threshold = item->valuedouble * item->valuedouble;
    }
    item = cJSON_GetObjectItem(json, "tpa");
    if (item)
        sysdata.tpa_value = item->valuedouble;

    item = cJSON_GetObjectItem(json, "level_mode_gain");
    if (item)
        sysdata.level_mode_gain = item->valuedouble;

    cJSON_Delete(json);

    save_pid_config();

    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_factorypid_handler(httpd_req_t *req)
{
    init_pid_factory();
    save_pid_config();
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_resetcrash_handler(httpd_req_t *req)
{
    reset_crash();
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_factorypwm_handler(httpd_req_t *req)
{
    init_pwm_factory();
    save_pwm_config();
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_gyro_calib_handler(httpd_req_t *req)
{
    gyro_calib();
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_calibroll_handler(httpd_req_t *req)
{
    vTaskDelay(pdMS_TO_TICKS(1000));
    calibrate_roll();
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_calibpitch_handler(httpd_req_t *req)
{
    vTaskDelay(pdMS_TO_TICKS(1000));
    calibrate_pitch();
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_postpwm_handler(httpd_req_t *req)
{
    char buf[512];
    int ret, remaining = req->content_len;

    if (remaining >= sizeof(buf))
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Payload trop grand");
        return ESP_FAIL;
    }

    if ((ret = httpd_req_recv(req, buf, remaining)) <= 0)
    {
        return ESP_FAIL;
    }
    buf[ret] = '\0'; // Fin de chaîne JSON

    // Parsing du JSON avec cJSON
    cJSON *json = cJSON_Parse(buf);
    if (json == NULL)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "JSON Invalide");
        return ESP_FAIL;
    }

    cJSON *item = cJSON_GetObjectItem(json, "channel0");
    if (item)
        sysdata.ouput_mapping[0] = item->valueint;
    item = cJSON_GetObjectItem(json, "channel1");
    if (item)
        sysdata.ouput_mapping[1] = item->valueint;
    item = cJSON_GetObjectItem(json, "channel2");
    if (item)
        sysdata.ouput_mapping[2] = item->valueint;
    item = cJSON_GetObjectItem(json, "channel3");
    if (item)
        sysdata.ouput_mapping[3] = item->valueint;
    item = cJSON_GetObjectItem(json, "channel4");
    if (item && NUM_PWM_OUPUTS > 3)
        sysdata.ouput_mapping[4] = item->valueint;
    item = cJSON_GetObjectItem(json, "channel5");
    if (item && NUM_PWM_OUPUTS > 4)
        sysdata.ouput_mapping[5] = item->valueint;


    item = cJSON_GetObjectItem(json, "esc_temp");
    if (item)
        sysdata.use_esc_temp = item->valueint;

    item = cJSON_GetObjectItem(json, "invert0");
    if (item)
        sysdata.invert_channel[0] = item->valueint;
    item = cJSON_GetObjectItem(json, "invert1");
    if (item)
        sysdata.invert_channel[1] = item->valueint;
    item = cJSON_GetObjectItem(json, "invert2");
    if (item)
        sysdata.invert_channel[2] = item->valueint;
    item = cJSON_GetObjectItem(json, "invert3");
    if (item)
        sysdata.invert_channel[3] = item->valueint;
    item = cJSON_GetObjectItem(json, "invert4");
    if (item && NUM_PWM_OUPUTS > 3)
        sysdata.invert_channel[4] = item->valueint;
    item = cJSON_GetObjectItem(json, "invert5");
    if (item && NUM_PWM_OUPUTS > 4)
        sysdata.invert_channel[5] = item->valueint;

    item = cJSON_GetObjectItem(json, "failsafe0");
    if (item)
        sysdata.failsafe_us[0] = item->valueint;
    item = cJSON_GetObjectItem(json, "failsafe1");
    if (item)
        sysdata.failsafe_us[1] = item->valueint;
    item = cJSON_GetObjectItem(json, "failsafe2");
    if (item)
        sysdata.failsafe_us[2] = item->valueint;
    item = cJSON_GetObjectItem(json, "failsafe3");
    if (item)
        sysdata.failsafe_us[3] = item->valueint;
    item = cJSON_GetObjectItem(json, "failsafe4");
    if (item && NUM_PWM_OUPUTS > 3)
        sysdata.failsafe_us[4] = item->valueint;
    item = cJSON_GetObjectItem(json, "failsafe5");
    if (item && NUM_PWM_OUPUTS > 4)
        sysdata.failsafe_us[5] = item->valueint;

    item = cJSON_GetObjectItem(json, "motor_magnets");
    if (item)
        sysdata.motor_magnets_count = item->valueint;

    cJSON_Delete(json);

    save_pwm_config();

    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t config_get_handler(httpd_req_t *req)
{
    // 1. Création de l'objet JSON racine
    cJSON *json = cJSON_CreateObject();
    if (json == NULL)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Échec allocation cJSON");
        return ESP_FAIL;
    }

    // Axis: Roll
    cJSON_AddNumberToObject(json, "roll_kp", sysdata.pid_roll.Kp);
    cJSON_AddNumberToObject(json, "roll_kd", sysdata.pid_roll.Kd * 100.0f);
    cJSON_AddNumberToObject(json, "roll_rate", sysdata.pid_roll.max_rate_degs);

    // Axis: Pitch
    cJSON_AddNumberToObject(json, "pitch_kp", sysdata.pid_pitch.Kp);
    cJSON_AddNumberToObject(json, "pitch_kd", sysdata.pid_pitch.Kd * 100.0f);
    cJSON_AddNumberToObject(json, "pitch_rate", sysdata.pid_pitch.max_rate_degs);

    // Axis: Yaw
    cJSON_AddNumberToObject(json, "yaw_kp", sysdata.pid_yaw.Kp);
    cJSON_AddNumberToObject(json, "yaw_kd", sysdata.pid_yaw.Kd * 100.0f);
    cJSON_AddNumberToObject(json, "yaw_rate", sysdata.pid_yaw.max_rate_degs);

    cJSON_AddNumberToObject(json, "master_kp_gain", sysdata.master_kp_gain_channel);
    cJSON_AddNumberToObject(json, "master_kd_gain", sysdata.master_kd_gain_channel);
    cJSON_AddNumberToObject(json, "instant_trim_channel", sysdata.instant_trim_channel);
    cJSON_AddNumberToObject(json, "level_mode_gain", sysdata.level_mode_gain);

    cJSON_AddNumberToObject(json, "flightmode", sysdata.flightmode);
    cJSON_AddNumberToObject(json, "flightmode_channel", sysdata.flightmode_channel);
    cJSON_AddStringToObject(json, "crash_reason", reset_reason_to_str(sysdata.crash_reasons[0]));

    cJSON_AddNumberToObject(json, "channel0", sysdata.ouput_mapping[0]);
    cJSON_AddNumberToObject(json, "channel1", sysdata.ouput_mapping[1]);
    cJSON_AddNumberToObject(json, "channel2", sysdata.ouput_mapping[2]);
    cJSON_AddNumberToObject(json, "channel3", sysdata.ouput_mapping[3]);
    if (NUM_PWM_OUPUTS > 3)
        cJSON_AddNumberToObject(json, "channel4", sysdata.ouput_mapping[4]);
    if (NUM_PWM_OUPUTS > 4)
        cJSON_AddNumberToObject(json, "channel5", sysdata.ouput_mapping[5]);

    cJSON_AddNumberToObject(json, "failsafe0", sysdata.failsafe_us[0]);
    cJSON_AddNumberToObject(json, "failsafe1", sysdata.failsafe_us[1]);
    cJSON_AddNumberToObject(json, "failsafe2", sysdata.failsafe_us[2]);
    cJSON_AddNumberToObject(json, "failsafe3", sysdata.failsafe_us[3]);
    if (NUM_PWM_OUPUTS > 3)
        cJSON_AddNumberToObject(json, "failsafe4", sysdata.failsafe_us[4]);
    if (NUM_PWM_OUPUTS > 4)
        cJSON_AddNumberToObject(json, "failsafe5", sysdata.failsafe_us[5]);

    cJSON_AddBoolToObject(json, "invert_channel0", sysdata.invert_channel[0]);
    cJSON_AddBoolToObject(json, "invert_channel1", sysdata.invert_channel[1]);
    cJSON_AddBoolToObject(json, "invert_channel2", sysdata.invert_channel[2]);
    cJSON_AddBoolToObject(json, "invert_channel3", sysdata.invert_channel[3]);
    if (NUM_PWM_OUPUTS > 3)
        cJSON_AddBoolToObject(json, "invert_channel4", sysdata.invert_channel[4]);
    if (NUM_PWM_OUPUTS > 4)
        cJSON_AddBoolToObject(json, "invert_channel5", sysdata.invert_channel[5]);

    cJSON_AddBoolToObject(json, "invertax", sysdata.invert_accel[0]);
    cJSON_AddBoolToObject(json, "invertay", sysdata.invert_accel[1]);
    cJSON_AddBoolToObject(json, "invertaz", sysdata.invert_accel[2]);
    cJSON_AddBoolToObject(json, "esc_temp", sysdata.use_esc_temp);

    float crash_threshold = (sysdata.crash_g_threshold < 0.0f) ? -1.0f : sqrtf(sysdata.crash_g_threshold);
    cJSON_AddNumberToObject(json, "crash_threshold", crash_threshold);

    cJSON_AddNumberToObject(json, "motor_magnets", sysdata.motor_magnets_count);
    cJSON_AddNumberToObject(json, "tpa", sysdata.tpa_value);

    // 3. Conversion de l'objet JSON en chaîne de caractères (non formatée = plus compacte)
    char *json_str = cJSON_PrintUnformatted(json);
    if (json_str == NULL)
    {
        cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Échec génération JSON");
        return ESP_FAIL;
    }

    // 4. Configuration des en-têtes HTTP et envoi
    httpd_resp_set_type(req, "application/json");
    // Optionnel: Évite que le navigateur garde en cache les anciens réglages
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");

    esp_err_t res = httpd_resp_sendstr(req, json_str);

    // 5. Libération obligatoire de la mémoire allouée par cJSON
    cJSON_Delete(json);
    free(json_str);

    return res;
}

static esp_err_t generate_204_handler(httpd_req_t *req)
{
    ESP_LOGI("HTTP", "generate_204 request: %s", req->uri);
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    // iOS requires content in the response to detect a captive portal, simply redirecting is not sufficient.
    httpd_resp_send(req, "Redirect to the captive portal", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_send(req, (const char *)pid_html_gz, pid_html_gz_len);

    return ESP_OK;
}

static esp_err_t output_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_send(req, (const char *)output_html_gz, output_html_gz_len);

    return ESP_OK;
}

esp_err_t http_404_error_handler(httpd_req_t *req, httpd_err_code_t err)
{
    // Set status
    httpd_resp_set_status(req, "303 See Other");
    // Redirect to the "/" root directory
    httpd_resp_set_hdr(req, "Location", "/");
    // iOS requires content in the response to detect a captive portal, simply redirecting is not sufficient.
    httpd_resp_send(req, "Redirect to the captive portal", HTTPD_RESP_USE_STRLEN);

    return ESP_OK;
}

static esp_err_t rtinfo_handler(httpd_req_t *req)
{
    gyro_data_t gyro_data;
    servo_data_t g_servo_data;
    get_gyro_data(&gyro_data);
    get_servo_data(&g_servo_data);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "gx", gyro_data.rot_x_low);
    cJSON_AddNumberToObject(root, "gy", gyro_data.rot_y_low);
    cJSON_AddNumberToObject(root, "gz", gyro_data.rot_z_low);

    cJSON_AddNumberToObject(root, "att_roll",  sysdata.attitude.roll_deg + sysdata.attitude_correction_rp[0]);
    cJSON_AddNumberToObject(root, "att_pitch", sysdata.attitude.pitch_deg + sysdata.attitude_correction_rp[1]);

    cJSON_AddNumberToObject(root, "ch1", g_servo_data.norm_values[0]);
    cJSON_AddNumberToObject(root, "ch2", g_servo_data.norm_values[1]);
    cJSON_AddNumberToObject(root, "ch3", g_servo_data.norm_values[2]);
    cJSON_AddNumberToObject(root, "ch4", g_servo_data.norm_values[3]);
    cJSON_AddNumberToObject(root, "ch5", g_servo_data.norm_values[4]);
    cJSON_AddNumberToObject(root, "ch6", g_servo_data.norm_values[5]);
    cJSON_AddNumberToObject(root, "ch7", g_servo_data.norm_values[6]);
    cJSON_AddNumberToObject(root, "ch8", g_servo_data.norm_values[7]);
    cJSON_AddNumberToObject(root, "ch9", g_servo_data.norm_values[8]);
    cJSON_AddNumberToObject(root, "ch10", g_servo_data.norm_values[9]);
    cJSON_AddNumberToObject(root, "ch11", g_servo_data.norm_values[10]);
    cJSON_AddNumberToObject(root, "ch12", g_servo_data.norm_values[11]);

    const char *json_response = cJSON_PrintUnformatted(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json_response);

    cJSON_Delete(root);
    free((void *)json_response);

    return ESP_OK;
}

static void wifi_init_softap(void)
{
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = strlen(WIFI_SSID),
            .channel = 1,
            .authmode = WIFI_AUTH_OPEN,
            .max_connection = 4,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(40));
}

int server_is_running(void)
{
    return (g_server_handle != NULL && dns_server_handle != NULL);
}

void stop_webserver(void)
{
    if (g_server_handle)
    {
        httpd_stop(g_server_handle);
        g_server_handle = NULL;
    }
    stop_dns_server(dns_server_handle);
    dns_server_handle = NULL;

    esp_wifi_set_mode(WIFI_MODE_NULL);
    esp_wifi_stop();
    esp_wifi_deinit();
    if (esp_netif_handle)
    {
        esp_netif_destroy(esp_netif_handle);
        esp_netif_handle = NULL;
    }
    // ESP_ERROR_CHECK(esp_event_loop_delete_default());
}

void start_webserver(void)
{
    static bool netif_init = false;
    if (!netif_init)
    {
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());
        netif_init = true;
    }

    esp_netif_handle = esp_netif_create_default_wifi_ap();

    esp_netif_ip_info_t ip_info = {0};
    IP4_ADDR(&ip_info.ip,      4, 3, 2, 1);
    IP4_ADDR(&ip_info.gw,      4, 3, 2, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_stop(esp_netif_handle));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(esp_netif_handle, &ip_info));

    wifi_init_softap();

    dhcp_set_captiveportal_url();

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_open_sockets = 13;
    config.max_uri_handlers = 20;
    config.lru_purge_enable = true;

    if (httpd_start(&g_server_handle, &config) == ESP_OK)
    {
        // Handler pour l'adresse racine
        httpd_uri_t root = {
            .uri = "/",
            .method = HTTP_GET,
            .handler = root_get_handler,
            .user_ctx = NULL};

        httpd_uri_t output = {
            .uri = "/output",
            .method = HTTP_GET,
            .handler = output_get_handler,
            .user_ctx = NULL};

        static const httpd_uri_t uri_config_post = {
            .uri = "/api/configpost",
            .method = HTTP_POST,
            .handler = config_post_handler, // Votre fonction
            .user_ctx = NULL};

        static const httpd_uri_t uri_configpwm_post = {
            .uri = "/api/configpwm",
            .method = HTTP_POST,
            .handler = config_postpwm_handler, // Votre fonction
            .user_ctx = NULL};

        static const httpd_uri_t uri_config_get = {
            .uri = "/api/config",
            .method = HTTP_GET,
            .handler = config_get_handler, // À implémenter pour renvoyer le JSON actuel
            .user_ctx = NULL};

        static const httpd_uri_t uri_factorypid_post = {
            .uri = "/api/pidfactory",
            .method = HTTP_POST,
            .handler = config_factorypid_handler, // Votre fonction
            .user_ctx = NULL};

        static const httpd_uri_t uri_resetcrash_post = {
            .uri = "/api/resetcrash",
            .method = HTTP_POST,
            .handler = config_resetcrash_handler, // Votre fonction
            .user_ctx = NULL};

        static const httpd_uri_t uri_factorypwm_post = {
            .uri = "/api/pwmfactory",
            .method = HTTP_POST,
            .handler = config_factorypwm_handler, // Votre fonction
            .user_ctx = NULL};

        static const httpd_uri_t uri_gyro_calib_post = {
            .uri = "/api/calibgyro",
            .method = HTTP_POST,
            .handler = config_gyro_calib_handler, // Votre fonction
            .user_ctx = NULL};

        httpd_uri_t uri_calibroll_handler = {
            .uri = "/api/calibroll",
            .method = HTTP_POST,
            .handler = config_calibroll_handler,
            .user_ctx = NULL};

        httpd_uri_t uri_calibpitch_handler = {
            .uri = "/api/calibpitch",
            .method = HTTP_POST,
            .handler = config_calibpitch_handler,
            .user_ctx = NULL};

        httpd_uri_t gen204b = {
            .uri = "/gen_204",
            .method = HTTP_GET,
            .handler = generate_204_handler,
            .user_ctx = NULL};

        httpd_uri_t generate204b = {
            .uri = "/generate_204",
            .method = HTTP_GET,
            .handler = generate_204_handler,
            .user_ctx = NULL};

        httpd_uri_t redirect = {
            .uri = "/redirect",
            .method = HTTP_GET,
            .handler = generate_204_handler,
            .user_ctx = NULL};

        httpd_uri_t uri_rthandler = {
            .uri = "/api/rtinfo",
            .method = HTTP_GET,
            .handler = rtinfo_handler,
            .user_ctx = NULL};

        httpd_register_err_handler(g_server_handle, HTTPD_404_NOT_FOUND, http_404_error_handler);
        httpd_register_uri_handler(g_server_handle, &root);
        httpd_register_uri_handler(g_server_handle, &output);
        httpd_register_uri_handler(g_server_handle, &uri_config_get);
        httpd_register_uri_handler(g_server_handle, &uri_config_post);
        httpd_register_uri_handler(g_server_handle, &uri_configpwm_post);
        httpd_register_uri_handler(g_server_handle, &uri_factorypid_post);
        httpd_register_uri_handler(g_server_handle, &uri_factorypwm_post);
        httpd_register_uri_handler(g_server_handle, &uri_resetcrash_post);
        httpd_register_uri_handler(g_server_handle, &uri_gyro_calib_post);
        httpd_register_uri_handler(g_server_handle, &gen204b);
        httpd_register_uri_handler(g_server_handle, &generate204b);
        httpd_register_uri_handler(g_server_handle, &redirect);
        httpd_register_uri_handler(g_server_handle, &uri_rthandler);
        httpd_register_uri_handler(g_server_handle, &uri_calibroll_handler);
        httpd_register_uri_handler(g_server_handle, &uri_calibpitch_handler);
    }

    dns_server_config_t dns_config = DNS_SERVER_CONFIG_SINGLE("*" /* all A queries */, "WIFI_AP_DEF" /* softAP netif ID */);
    dns_server_handle = start_dns_server(&dns_config);
}