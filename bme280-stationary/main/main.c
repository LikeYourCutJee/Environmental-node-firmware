#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "mqtt_client.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "cJSON.h"

static void init_mqtt_topics(void);
static void snapshot_sensor_values(float temperature_c, float humidity_pct, float pressure_hpa);
static bool  mqtt_topic_equals(const esp_mqtt_event_handle_t event, const char *topic);
static void handle_var_get_request(const char *payload, int payload_len);
static void publish_var_response(const char *request_id,
                                 const char *name,
                                 cJSON *value_node,
                                 const char *status,
                                 const char *error,
                                 int64_t timestamp_ms);

#define WIFI_SSID_DEFAULT      "SSID"
#define WIFI_PASS_DEFAULT      "PASSWORD"
#define WIFI_MAX_RETRY         5

#define MQTT_BROKER_URI_DEFAULT        "mqtt://192.168.68.58"
#define MQTT_TOPIC_JSON_DEFAULT        "esp32/bme280"
#define MQTT_PUBLISH_PERIOD_MS_DEFAULT 5000

#define I2C_PORT          I2C_NUM_0
#define I2C_SDA_GPIO_DEFAULT      21
#define I2C_SCL_GPIO_DEFAULT      22
#define I2C_FREQ_HZ_DEFAULT       100000
#define BME280_ADDR_DEFAULT       0x76

static const char *DEVICE_USERNAME_DEFAULT = "device123";

static char s_topic_cmd_filter[128];
static char s_topic_vars_get[128];
static char s_topic_vars_response[128];

typedef struct {
    char wifi_ssid[33];
    char wifi_pass[65];

    char mqtt_broker_uri[128];
    char mqtt_topic_json[64];
    int32_t mqtt_publish_period_ms;

    int32_t i2c_sda_gpio;
    int32_t i2c_scl_gpio;
    int32_t i2c_freq_hz;
    int32_t bme280_addr;

    char device_username[64];
} runtime_config_t;

static runtime_config_t s_cfg;
static nvs_handle_t s_nvs_cfg = 0;
static SemaphoreHandle_t s_cfg_mu;

static void cfg_init_defaults(runtime_config_t *cfg);
static void cfg_load_from_nvs(runtime_config_t *cfg);
static void cfg_save_to_nvs(const runtime_config_t *cfg);
static void cfg_console_task(void *arg);
static void cfg_print(const runtime_config_t *cfg);
static bool cfg_set_kv(runtime_config_t *cfg, const char *key, const char *value, bool *needs_reboot);
static void console_write(const char *s);

static void log_apply(void);
static bool parse_log_level(const char *s, esp_log_level_t *out);

#define WIFI_SSID      "Katya"
#define WIFI_PASS      "Katushka_200425"
#define WIFI_MAX_RETRY 5

#define MQTT_BROKER_URI "mqtt://192.168.68.58"
#define MQTT_TOPIC_JSON "esp32/bme280"
#define MQTT_PUBLISH_PERIOD_MS 5000

#define I2C_PORT          I2C_NUM_0
#define I2C_SDA_GPIO      21
#define I2C_SCL_GPIO      22
#define I2C_FREQ_HZ       100000
#define BME280_ADDR       0x76

typedef struct {
    float   temperature;
    float   humidity;
    float   pressure;
    int64_t timestamp_ms;
    bool    valid;
} sensor_snapshot_t;

static sensor_snapshot_t s_last_snapshot = {0};

static const char *TAG = "BME280_MQTT";

static bool s_log_enabled = false;
static esp_log_level_t s_log_level = ESP_LOG_INFO;

static void log_apply(void)
{
    esp_log_level_set("*", s_log_enabled ? s_log_level : ESP_LOG_NONE);
}

static bool parse_log_level(const char *s, esp_log_level_t *out)
{
    if (!s || !*s || !out) return false;
    if (strcmp(s, "none") == 0)    { *out = ESP_LOG_NONE;    return true; }
    if (strcmp(s, "error") == 0)   { *out = ESP_LOG_ERROR;   return true; }
    if (strcmp(s, "warn") == 0)    { *out = ESP_LOG_WARN;    return true; }
    if (strcmp(s, "info") == 0)    { *out = ESP_LOG_INFO;    return true; }
    if (strcmp(s, "debug") == 0)   { *out = ESP_LOG_DEBUG;   return true; }
    if (strcmp(s, "verbose") == 0) { *out = ESP_LOG_VERBOSE; return true; }
    return false;
}

static EventGroupHandle_t s_wifi_event_group;
static int s_retry_num = 0;
#define WIFI_CONNECTED_BIT BIT0

static esp_mqtt_client_handle_t s_mqtt = NULL;

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;
    int32_t  t_fine;
} bme280_calib_data_t;

static bme280_calib_data_t bme_calib;

static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = (gpio_num_t)s_cfg.i2c_sda_gpio,
        .scl_io_num = (gpio_num_t)s_cfg.i2c_scl_gpio,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = (uint32_t)s_cfg.i2c_freq_hz,
        .clk_flags = 0,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_PORT, &conf));
    return i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0);
}

static esp_err_t bme280_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = { reg, value };
    return i2c_master_write_to_device(I2C_PORT, (uint8_t)s_cfg.bme280_addr, data, sizeof(data), pdMS_TO_TICKS(100));
}

static esp_err_t bme280_read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_write_read_device(I2C_PORT, (uint8_t)s_cfg.bme280_addr, &reg, 1, data, len, pdMS_TO_TICKS(100));
}

static bool bme280_probe(void) __attribute__((unused));
static bool bme280_probe(void)
{
    esp_err_t err = i2c_master_write_to_device(I2C_PORT, BME280_ADDR, NULL, 0, pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BME280 not responding on I2C addr 0x%02X, err=0x%x", BME280_ADDR, err);
        return false;
    }
    return true;
}

static esp_err_t bme280_read_calib_data(void)
{
    uint8_t buf[26];
    esp_err_t err;

    err = bme280_read_regs(0x88, buf, 24);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read T/P calib data, err=0x%x", err);
        return err;
    }
    bme_calib.dig_T1 = (uint16_t)(buf[1] << 8 | buf[0]);
    bme_calib.dig_T2 = (int16_t)(buf[3] << 8 | buf[2]);
    bme_calib.dig_T3 = (int16_t)(buf[5] << 8 | buf[4]);

    bme_calib.dig_P1 = (uint16_t)(buf[7] << 8 | buf[6]);
    bme_calib.dig_P2 = (int16_t)(buf[9] << 8 | buf[8]);
    bme_calib.dig_P3 = (int16_t)(buf[11] << 8 | buf[10]);
    bme_calib.dig_P4 = (int16_t)(buf[13] << 8 | buf[12]);
    bme_calib.dig_P5 = (int16_t)(buf[15] << 8 | buf[14]);
    bme_calib.dig_P6 = (int16_t)(buf[17] << 8 | buf[16]);
    bme_calib.dig_P7 = (int16_t)(buf[19] << 8 | buf[18]);
    bme_calib.dig_P8 = (int16_t)(buf[21] << 8 | buf[20]);
    bme_calib.dig_P9 = (int16_t)(buf[23] << 8 | buf[22]);

    err = bme280_read_regs(0xA1, &bme_calib.dig_H1, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read H1 calib data, err=0x%x", err);
        return err;
    }

    uint8_t hbuf[7];
    err = bme280_read_regs(0xE1, hbuf, 7);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read H2..H6 calib data, err=0x%x", err);
        return err;
    }
    bme_calib.dig_H2 = (int16_t)(hbuf[1] << 8 | hbuf[0]);
    bme_calib.dig_H3 = hbuf[2];
    bme_calib.dig_H4 = (int16_t)((hbuf[3] << 4) | (hbuf[4] & 0x0F));
    bme_calib.dig_H5 = (int16_t)((hbuf[5] << 4) | (hbuf[4] >> 4));
    bme_calib.dig_H6 = (int8_t)hbuf[6];

    return ESP_OK;
}

static esp_err_t bme280_init(void)
{
    uint8_t id = 0;
    esp_err_t err = bme280_read_regs(0xD0, &id, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read chip id, err=0x%x", err);
        return err;
    }
    ESP_LOGI(TAG, "BME280 chip id read: 0x%02X", id);
    if (id != 0x60) {
        ESP_LOGE(TAG, "Unexpected BME280 id=0x%02X (addr=0x%02X)", id, BME280_ADDR);
        return ESP_FAIL;
    }

    err = bme280_write_reg(0xE0, 0xB6);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reset BME280, err=0x%x", err);
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    err = bme280_read_calib_data();
    if (err != ESP_OK) {
        return err;
    }

    err = bme280_write_reg(0xF2, 0x01);
    if (err != ESP_OK) return err;

    err = bme280_write_reg(0xF4, 0x27);
    if (err != ESP_OK) return err;

    err = bme280_write_reg(0xF5, 0xA0);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "BME280 initialized");
    return ESP_OK;
}

static float bme280_compensate_temp(int32_t adc_T)
{
    int32_t var1, var2;
    var1 = ((((adc_T >> 3) - ((int32_t)bme_calib.dig_T1 << 1))) * (int32_t)bme_calib.dig_T2) >> 11;
    var2 = (((((adc_T >> 4) - (int32_t)bme_calib.dig_T1) *
              ((adc_T >> 4) - (int32_t)bme_calib.dig_T1)) >> 12) *
            (int32_t)bme_calib.dig_T3) >> 14;
    bme_calib.t_fine = var1 + var2;
    float T = (bme_calib.t_fine * 5 + 128) >> 8;
    return T / 100.0f;
}

static float bme280_compensate_pressure(int32_t adc_P)
{
    int64_t var1, var2, p;
    var1 = ((int64_t)bme_calib.t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)bme_calib.dig_P6;
    var2 = var2 + ((var1 * (int64_t)bme_calib.dig_P5) << 17);
    var2 = var2 + (((int64_t)bme_calib.dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)bme_calib.dig_P3) >> 8) +
           ((var1 * (int64_t)bme_calib.dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)bme_calib.dig_P1) >> 33;

    if (var1 == 0) {
        return 0;
    }
    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)bme_calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)bme_calib.dig_P8) * p) >> 19;

    p = ((p + var1 + var2) >> 8) + (((int64_t)bme_calib.dig_P7) << 4);
    return (float)p / 25600.0f;
}

static float bme280_compensate_humidity(int32_t adc_H)
{
    int32_t v_x1_u32r;

    v_x1_u32r = (bme_calib.t_fine - ((int32_t)76800));
    v_x1_u32r = (((((adc_H << 14) - (((int32_t)bme_calib.dig_H4) << 20) -
                    (((int32_t)bme_calib.dig_H5) * v_x1_u32r)) + ((int32_t)16384)) >> 15) *
                 (((((((v_x1_u32r * ((int32_t)bme_calib.dig_H6)) >> 10) *
                      (((v_x1_u32r * ((int32_t)bme_calib.dig_H3)) >> 11) + 32768)) >> 10) +
                    2097152) * ((int32_t)bme_calib.dig_H2) + 8192) >> 14));
    v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) *
                               ((int32_t)bme_calib.dig_H1)) >> 4));
    v_x1_u32r = (v_x1_u32r < 0 ? 0 : v_x1_u32r);
    v_x1_u32r = (v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r);
    float h = (v_x1_u32r >> 12);
    return h / 1024.0f;
}

static esp_err_t bme280_read_measurements(float *temperature, float *pressure, float *humidity)
{
    uint8_t data[8];
    ESP_ERROR_CHECK(bme280_read_regs(0xF7, data, 8));

    int32_t adc_P = (int32_t)(((uint32_t)data[0] << 12) | ((uint32_t)data[1] << 4) | (data[2] >> 4));
    int32_t adc_T = (int32_t)(((uint32_t)data[3] << 12) | ((uint32_t)data[4] << 4) | (data[5] >> 4));
    int32_t adc_H = (int32_t)(((uint32_t)data[6] << 8) | data[7]);

    *temperature = bme280_compensate_temp(adc_T);
    *pressure    = bme280_compensate_pressure(adc_P);
    *humidity    = bme280_compensate_humidity(adc_H);
    return ESP_OK;
}

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < WIFI_MAX_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "retry to connect to the AP");
        } else {
            xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        }
        ESP_LOGI(TAG, "connect to the AP fail");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT,
        ESP_EVENT_ANY_ID,
        &wifi_event_handler,
        NULL,
        NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT,
        IP_EVENT_STA_GOT_IP,
        &wifi_event_handler,
        NULL,
        NULL));

    wifi_config_t wifi_config = { 0 };
    strncpy((char *)wifi_config.sta.ssid, s_cfg.wifi_ssid, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, s_cfg.wifi_pass, sizeof(wifi_config.sta.password) - 1);
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "wifi_init_sta finished. ssid=%s", s_cfg.wifi_ssid);
}

static void mqtt_event_handler(void *handler_args,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
    esp_mqtt_client_handle_t client = event->client;

    switch (event->event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected");
        init_mqtt_topics();
        esp_mqtt_client_subscribe(client, s_topic_cmd_filter, 1);
        esp_mqtt_client_subscribe(client, s_topic_vars_get,   1);
        break;

    case MQTT_EVENT_DATA:
        ESP_LOGI(TAG, "MQTT_EVENT_DATA: topic=%.*s", event->topic_len, event->topic);

        if (mqtt_topic_equals(event, s_topic_vars_get)) {
            handle_var_get_request(event->data, event->data_len);
            break;
        }

        break;

    default:
        break;
    }
}

static void mqtt_start(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = s_cfg.mqtt_broker_uri,
        .credentials.username = s_cfg.device_username,
    };
    s_mqtt = esp_mqtt_client_init(&mqtt_cfg);

    esp_mqtt_client_register_event(s_mqtt, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(s_mqtt);
}

static void bme280_mqtt_task(void *pvParameters)
{
    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    mqtt_start();

    float t, p, h;
    char json[128];

    while (1) {
        if (bme280_read_measurements(&t, &p, &h) == ESP_OK) {
            ESP_LOGI(TAG, "T=%.2f C, H=%.2f %%, P=%.2f hPa", t, h, p);
            snprintf(json, sizeof(json),
                     "{\"temperature\":%.2f,\"humidity\":%.2f,\"pressure\":%.2f}",
                     t, h, p);
            if (s_mqtt) {
                esp_mqtt_client_publish(s_mqtt, s_cfg.mqtt_topic_json, json, 0, 1, 0);
            }
            snapshot_sensor_values(t, h, p);
        } else {
            ESP_LOGW(TAG, "Failed to read BME280 data");
        }

        int32_t delay_ms;
        xSemaphoreTake(s_cfg_mu, portMAX_DELAY);
        delay_ms = s_cfg.mqtt_publish_period_ms;
        xSemaphoreGive(s_cfg_mu);

        if (delay_ms < 200) delay_ms = 200;
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}

void app_main(void)
{
    s_log_enabled = false;
    log_apply();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_cfg_mu = xSemaphoreCreateMutex();
    if (!s_cfg_mu) {
        ESP_LOGE(TAG, "cfg mutex OOM");
        return;
    }

    ESP_ERROR_CHECK(nvs_open("cfg", NVS_READWRITE, &s_nvs_cfg));

    cfg_init_defaults(&s_cfg);
    cfg_load_from_nvs(&s_cfg);

    xTaskCreate(&cfg_console_task, "cfg_console", 4096, NULL, 4, NULL);

    ESP_LOGI(TAG, "Starting BME280 MQTT example (device=%s, mqtt=%s, topic=%s)",
             s_cfg.device_username, s_cfg.mqtt_broker_uri, s_cfg.mqtt_topic_json);

    ESP_ERROR_CHECK(i2c_master_init());

    esp_err_t bme_err = bme280_init();
    if (bme_err != ESP_OK) {
        ESP_LOGE(TAG, "BME280 init failed (err=0x%x), MQTT task will not start", bme_err);
        wifi_init_sta();
        return;
    }

    wifi_init_sta();
    init_mqtt_topics();
    xTaskCreate(&bme280_mqtt_task, "bme280_mqtt_task", 4096, NULL, 5, NULL);
}

static void init_mqtt_topics(void)
{
    snprintf(s_topic_cmd_filter, sizeof(s_topic_cmd_filter),
             "devices/%s/cmd/+", s_cfg.device_username);
    snprintf(s_topic_vars_get, sizeof(s_topic_vars_get),
             "devices/%s/vars/get", s_cfg.device_username);
    snprintf(s_topic_vars_response, sizeof(s_topic_vars_response),
             "devices/%s/vars/response", s_cfg.device_username);
}

static void snapshot_sensor_values(float temperature_c, float humidity_pct, float pressure_hpa)
{
    s_last_snapshot.temperature  = temperature_c;
    s_last_snapshot.humidity     = humidity_pct;
    s_last_snapshot.pressure     = pressure_hpa;
    s_last_snapshot.timestamp_ms = esp_timer_get_time() / 1000;
    s_last_snapshot.valid        = true;
}

static bool mqtt_topic_equals(const esp_mqtt_event_handle_t event, const char *topic)
{
    if (!event || !topic) return false;
    int topic_len = event->topic_len;
    if (topic_len <= 0) topic_len = strlen(event->topic);
    return (strlen(topic) == (size_t)topic_len) &&
           (memcmp(event->topic, topic, topic_len) == 0);
}

static void handle_var_get_request(const char *payload, int payload_len)
{
    if (!payload || payload_len <= 0) {
        ESP_LOGW(TAG, "vars/get: empty payload");
        return;
    }

    ESP_LOGI(TAG, "vars/get request raw: %.*s", payload_len, payload);

    char *buf = malloc(payload_len + 1);
    if (!buf) {
        ESP_LOGE(TAG, "vars/get: OOM");
        return;
    }
    memcpy(buf, payload, payload_len);
    buf[payload_len] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        ESP_LOGW(TAG, "vars/get: invalid JSON");
        return;
    }

    const cJSON *j_req_id = cJSON_GetObjectItemCaseSensitive(root, "requestId");
    const cJSON *j_name   = cJSON_GetObjectItemCaseSensitive(root, "name");
    const char *request_id = cJSON_IsString(j_req_id) ? j_req_id->valuestring : NULL;
    const char *name       = cJSON_IsString(j_name)   ? j_name->valuestring   : NULL;

    if (!request_id || !name) {
        ESP_LOGW(TAG, "vars/get: missing requestId or name");
        cJSON_Delete(root);
        return;
    }

    ESP_LOGI(TAG, "vars/get parsed: requestId=\"%s\", name=\"%s\"", request_id, name);

    cJSON *value_node = NULL;
    const char *status = "ok";
    const char *error  = NULL;
    int64_t ts = s_last_snapshot.timestamp_ms;

    if (!s_last_snapshot.valid) {
        status = "error";
        error  = "no_sensor_data";
    } else if (strcmp(name, "temperature") == 0) {
        value_node = cJSON_CreateNumber(s_last_snapshot.temperature);
    } else if (strcmp(name, "humidity") == 0) {
        value_node = cJSON_CreateNumber(s_last_snapshot.humidity);
    } else if (strcmp(name, "pressure") == 0) {
        value_node = cJSON_CreateNumber(s_last_snapshot.pressure);
    } else if (strcmp(name, "all") == 0) {
        cJSON *obj = cJSON_CreateObject();
        if (obj) {
            cJSON_AddNumberToObject(obj, "temperature", s_last_snapshot.temperature);
            cJSON_AddNumberToObject(obj, "humidity",    s_last_snapshot.humidity);
            cJSON_AddNumberToObject(obj, "pressure",    s_last_snapshot.pressure);
        }
        value_node = obj;
    } else {
        status = "error";
        error  = "unknown_variable";
    }

    if (status && strcmp(status, "ok") == 0) {
        ESP_LOGI(TAG, "vars/get response will be OK: requestId=\"%s\", name=\"%s\"", request_id, name);
    } else {
        ESP_LOGW(TAG, "vars/get response will be ERROR: requestId=\"%s\", name=\"%s\", error=\"%s\"",
                 request_id, name, error ? error : "none");
    }

    publish_var_response(request_id, name, value_node, status, error, ts);

    if (value_node) {
        cJSON_Delete(value_node);
    }
    cJSON_Delete(root);
}

static void publish_var_response(const char *request_id,
                                 const char *name,
                                 cJSON *value_node,
                                 const char *status,
                                 const char *error,
                                 int64_t timestamp_ms)
{
    if (!s_mqtt) return;

    cJSON *root = cJSON_CreateObject();
    if (!root) return;

    cJSON_AddStringToObject(root, "requestId", request_id ? request_id : "");
    cJSON_AddStringToObject(root, "name",      name ? name : "");
    if (value_node) {
        cJSON_AddItemToObject(root, "value", cJSON_Duplicate(value_node, 1));
    } else {
        cJSON_AddNullToObject(root, "value");
    }
    cJSON_AddStringToObject(root, "status", status ? status : "error");
    cJSON_AddNumberToObject(root, "timestamp", (double)timestamp_ms);
    if (error) {
        cJSON_AddStringToObject(root, "error", error);
    } else {
        cJSON_AddNullToObject(root, "error");
    }

    char *json_str = cJSON_PrintUnformatted(root);
    if (!json_str) {
        cJSON_Delete(root);
        return;
    }

    ESP_LOGI(TAG, "vars/response JSON: %s", json_str);

    int msg_id = esp_mqtt_client_publish(s_mqtt,
                                         s_topic_vars_response,
                                         json_str,
                                         0,
                                         0,
                                         0);
    ESP_LOGI(TAG, "vars/response published, msg_id=%d, topic=%s", msg_id, s_topic_vars_response);

    cJSON_free(json_str);
    cJSON_Delete(root);
}

static void cfg_init_defaults(runtime_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    strncpy(cfg->wifi_ssid, WIFI_SSID_DEFAULT, sizeof(cfg->wifi_ssid) - 1);
    strncpy(cfg->wifi_pass, WIFI_PASS_DEFAULT, sizeof(cfg->wifi_pass) - 1);

    strncpy(cfg->mqtt_broker_uri, MQTT_BROKER_URI_DEFAULT, sizeof(cfg->mqtt_broker_uri) - 1);
    strncpy(cfg->mqtt_topic_json, MQTT_TOPIC_JSON_DEFAULT, sizeof(cfg->mqtt_topic_json) - 1);
    cfg->mqtt_publish_period_ms = MQTT_PUBLISH_PERIOD_MS_DEFAULT;

    cfg->i2c_sda_gpio = I2C_SDA_GPIO_DEFAULT;
    cfg->i2c_scl_gpio = I2C_SCL_GPIO_DEFAULT;
    cfg->i2c_freq_hz  = I2C_FREQ_HZ_DEFAULT;
    cfg->bme280_addr  = BME280_ADDR_DEFAULT;

    strncpy(cfg->device_username, DEVICE_USERNAME_DEFAULT, sizeof(cfg->device_username) - 1);
}

static void cfg_load_from_nvs(runtime_config_t *cfg)
{
    if (!s_nvs_cfg) return;

    size_t len = 0;
    if (nvs_get_str(s_nvs_cfg, "wifi_ssid", NULL, &len) == ESP_OK && len > 0 && len < sizeof(cfg->wifi_ssid)) {
        nvs_get_str(s_nvs_cfg, "wifi_ssid", cfg->wifi_ssid, &len);
    }
    len = 0;
    if (nvs_get_str(s_nvs_cfg, "wifi_pass", NULL, &len) == ESP_OK && len > 0 && len < sizeof(cfg->wifi_pass)) {
        nvs_get_str(s_nvs_cfg, "wifi_pass", cfg->wifi_pass, &len);
    }
    len = 0;
    if (nvs_get_str(s_nvs_cfg, "mqtt_uri", NULL, &len) == ESP_OK && len > 0 && len < sizeof(cfg->mqtt_broker_uri)) {
        nvs_get_str(s_nvs_cfg, "mqtt_uri", cfg->mqtt_broker_uri, &len);
    }
    len = 0;
    if (nvs_get_str(s_nvs_cfg, "mqtt_topic", NULL, &len) == ESP_OK && len > 0 && len < sizeof(cfg->mqtt_topic_json)) {
        nvs_get_str(s_nvs_cfg, "mqtt_topic", cfg->mqtt_topic_json, &len);
    }
    len = 0;
    if (nvs_get_str(s_nvs_cfg, "device", NULL, &len) == ESP_OK && len > 0 && len < sizeof(cfg->device_username)) {
        nvs_get_str(s_nvs_cfg, "device", cfg->device_username, &len);
    }

    int32_t v = 0;
    if (nvs_get_i32(s_nvs_cfg, "pub_ms", &v) == ESP_OK) cfg->mqtt_publish_period_ms = v;
    if (nvs_get_i32(s_nvs_cfg, "i2c_sda", &v) == ESP_OK) cfg->i2c_sda_gpio = v;
    if (nvs_get_i32(s_nvs_cfg, "i2c_scl", &v) == ESP_OK) cfg->i2c_scl_gpio = v;
    if (nvs_get_i32(s_nvs_cfg, "i2c_hz", &v)  == ESP_OK) cfg->i2c_freq_hz  = v;
    if (nvs_get_i32(s_nvs_cfg, "bme_addr", &v)== ESP_OK) cfg->bme280_addr  = v;
}

static void cfg_save_to_nvs(const runtime_config_t *cfg)
{
    if (!s_nvs_cfg) return;

    nvs_set_str(s_nvs_cfg, "wifi_ssid", cfg->wifi_ssid);
    nvs_set_str(s_nvs_cfg, "wifi_pass", cfg->wifi_pass);
    nvs_set_str(s_nvs_cfg, "mqtt_uri",  cfg->mqtt_broker_uri);
    nvs_set_str(s_nvs_cfg, "mqtt_topic",cfg->mqtt_topic_json);
    nvs_set_str(s_nvs_cfg, "device",    cfg->device_username);

    nvs_set_i32(s_nvs_cfg, "pub_ms",   cfg->mqtt_publish_period_ms);
    nvs_set_i32(s_nvs_cfg, "i2c_sda",  cfg->i2c_sda_gpio);
    nvs_set_i32(s_nvs_cfg, "i2c_scl",  cfg->i2c_scl_gpio);
    nvs_set_i32(s_nvs_cfg, "i2c_hz",   cfg->i2c_freq_hz);
    nvs_set_i32(s_nvs_cfg, "bme_addr", cfg->bme280_addr);

    nvs_commit(s_nvs_cfg);
}

static void cfg_print(const runtime_config_t *cfg)
{
    char buf[512];
    snprintf(buf, sizeof(buf),
             "wifi_ssid=%s\r\n"
             "wifi_pass=%s\r\n"
             "mqtt_uri=%s\r\n"
             "mqtt_topic=%s\r\n"
             "pub_ms=%d\r\n"
             "i2c_sda=%d\r\n"
             "i2c_scl=%d\r\n"
             "i2c_hz=%d\r\n"
             "bme_addr=0x%02X\r\n"
             "device=%s\r\n",
             cfg->wifi_ssid,
             (strlen(cfg->wifi_pass) ? "********" : ""),
             cfg->mqtt_broker_uri,
             cfg->mqtt_topic_json,
             (int)cfg->mqtt_publish_period_ms,
             (int)cfg->i2c_sda_gpio,
             (int)cfg->i2c_scl_gpio,
             (int)cfg->i2c_freq_hz,
             (unsigned)(cfg->bme280_addr & 0xFF),
             cfg->device_username);
    console_write(buf);
}

static bool parse_i32(const char *s, int32_t *out)
{
    if (!s || !*s) return false;
    char *end = NULL;
    long v = strtol(s, &end, 0);
    if (end == s || *end != '\0') return false;
    *out = (int32_t)v;
    return true;
}

static bool cfg_set_kv(runtime_config_t *cfg, const char *key, const char *value, bool *needs_reboot)
{
    if (!key || !value) return false;
    if (needs_reboot) *needs_reboot = false;

    if (strcmp(key, "wifi_ssid") == 0) {
        strncpy(cfg->wifi_ssid, value, sizeof(cfg->wifi_ssid) - 1);
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "wifi_pass") == 0) {
        strncpy(cfg->wifi_pass, value, sizeof(cfg->wifi_pass) - 1);
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "mqtt_uri") == 0) {
        strncpy(cfg->mqtt_broker_uri, value, sizeof(cfg->mqtt_broker_uri) - 1);
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "mqtt_topic") == 0) {
        strncpy(cfg->mqtt_topic_json, value, sizeof(cfg->mqtt_topic_json) - 1);
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "device") == 0) {
        strncpy(cfg->device_username, value, sizeof(cfg->device_username) - 1);
        if (needs_reboot) *needs_reboot = true;
        return true;
    }

    int32_t v = 0;
    if (strcmp(key, "pub_ms") == 0 && parse_i32(value, &v)) {
        cfg->mqtt_publish_period_ms = v;
        return true;
    }
    if (strcmp(key, "i2c_sda") == 0 && parse_i32(value, &v)) {
        cfg->i2c_sda_gpio = v;
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "i2c_scl") == 0 && parse_i32(value, &v)) {
        cfg->i2c_scl_gpio = v;
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "i2c_hz") == 0 && parse_i32(value, &v)) {
        cfg->i2c_freq_hz = v;
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "bme_addr") == 0 && parse_i32(value, &v)) {
        cfg->bme280_addr = v;
        if (needs_reboot) *needs_reboot = true;
        return true;
    }

    return false;
}

static void console_write(const char *s)
{
    if (!s) return;
    uart_write_bytes(UART_NUM_0, s, (int)strlen(s));
}

static void cfg_console_task(void *arg)
{
    (void)arg;

    uart_config_t uc = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_0, &uc);
    uart_driver_install(UART_NUM_0, 2048, 0, 0, NULL, 0);

    console_write(
        "\r\nCFG console ready.\r\n"
        "Commands:\r\n"
        "  list\r\n"
        "  get <key>\r\n"
        "  set <key> <value>\r\n"
        "  log on|off\r\n"
        "  log level none|error|warn|info|debug|verbose\r\n"
        "  reboot\r\n"
        "  factory_reset\r\n"
        "Keys: wifi_ssid wifi_pass mqtt_uri mqtt_topic pub_ms i2c_sda i2c_scl i2c_hz bme_addr device\r\n\r\n> "
    );

    char line[256];
    size_t pos = 0;

    bool prev_was_cr = false;

    while (1) {
        uint8_t ch;
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100));
        if (n <= 0) continue;

        if (ch == '\r') {
            ch = '\n';
            prev_was_cr = true;
        } else if (ch == '\n' && prev_was_cr) {
            prev_was_cr = false;
            continue;
        } else {
            prev_was_cr = false;
        }

        if (ch == '\
        return true;
    }
    if (strcmp(key, "i2c_scl") == 0 && parse_i32(value, &v)) {
        cfg->i2c_scl_gpio = v;
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "i2c_hz") == 0 && parse_i32(value, &v)) {
        cfg->i2c_freq_hz = v;
        if (needs_reboot) *needs_reboot = true;
        return true;
    }
    if (strcmp(key, "bme_addr") == 0 && parse_i32(value, &v)) {
        cfg->bme280_addr = v;
        if (needs_reboot) *needs_reboot = true;
        return true;
    }

    return false;
}

// ===== Minimal USB(UART0) console =====
static void console_write(const char *s)
{
    if (!s) return;
    uart_write_bytes(UART_NUM_0, s, (int)strlen(s));
}

static void cfg_console_task(void *arg)
{
    (void)arg;

    // UART0 driver for RX (TX already used by logs; driver is OK)
    uart_config_t uc = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_0, &uc);
    uart_driver_install(UART_NUM_0, 2048, 0, 0, NULL, 0);

    console_write(
        "\r\nCFG console ready.\r\n"
        "Commands:\r\n"
        "  list\r\n"
        "  get <key>\r\n"
        "  set <key> <value>\r\n"
        "  log on|off\r\n"
        "  log level none|error|warn|info|debug|verbose\r\n"
        "  reboot\r\n"
        "  factory_reset\r\n"
        "Keys: wifi_ssid wifi_pass mqtt_uri mqtt_topic pub_ms i2c_sda i2c_scl i2c_hz bme_addr device\r\n\r\n> "
    );

    char line[256];
    size_t pos = 0;

    bool prev_was_cr = false; // ADD: for CRLF handling

    while (1) {
        uint8_t ch;
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100));
        if (n <= 0) continue;

        // FIX: handle Enter from different terminals: CR, LF, or CRLF
        if (ch == '\r') {
            ch = '\n';
            prev_was_cr = true;
        } else if (ch == '\n' && prev_was_cr) {
            prev_was_cr = false;
            continue; // swallow LF after CR
        } else {
            prev_was_cr = false;
        }

        if (ch == '\n') {
            line[pos] = '\0';
            console_write("\r\n");

            // trim leading spaces
            char *p = line;
            while (*p == ' ' || *p == '\t') p++;

            if (*p == '\0') {
                console_write("> ");
                pos = 0;
                continue;
            }

            if (strcmp(p, "list") == 0) {
                xSemaphoreTake(s_cfg_mu, portMAX_DELAY);
                cfg_print(&s_cfg);
                xSemaphoreGive(s_cfg_mu);
                console_write("> ");
                pos = 0;
                continue;
            }

            if (strcmp(p, "reboot") == 0) {
                console_write("restarting...\r\n");
                vTaskDelay(pdMS_TO_TICKS(100));
                esp_restart();
            }

            if (strcmp(p, "factory_reset") == 0) {
                console_write("clearing cfg namespace...\r\n");
                nvs_erase_all(s_nvs_cfg);
                nvs_commit(s_nvs_cfg);

                xSemaphoreTake(s_cfg_mu, portMAX_DELAY);
                cfg_init_defaults(&s_cfg);
                xSemaphoreGive(s_cfg_mu);

                console_write("done. reboot recommended.\r\n> ");
                pos = 0;
                continue;
            }

            if (strncmp(p, "get ", 4) == 0) {
                const char *key = p + 4;
                while (*key == ' ' || *key == '\t') key++;

                xSemaphoreTake(s_cfg_mu, portMAX_DELAY);
                if (strcmp(key, "wifi_ssid") == 0) { console_write(s_cfg.wifi_ssid); console_write("\r\n"); }
                else if (strcmp(key, "wifi_pass") == 0) { console_write("********\r\n"); }
                else if (strcmp(key, "mqtt_uri") == 0) { console_write(s_cfg.mqtt_broker_uri); console_write("\r\n"); }
                else if (strcmp(key, "mqtt_topic") == 0) { console_write(s_cfg.mqtt_topic_json); console_write("\r\n"); }
                else if (strcmp(key, "device") == 0) { console_write(s_cfg.device_username); console_write("\r\n"); }
                else {
                    char tmp[64];
                    snprintf(tmp, sizeof(tmp), "unknown key: %s\r\n", key);
                    console_write(tmp);
                }
                xSemaphoreGive(s_cfg_mu);

                console_write("> ");
                pos = 0;
                continue;
            }

            if (strncmp(p, "set ", 4) == 0) {
                char *key = p + 4;
                while (*key == ' ' || *key == '\t') key++;

                char *sp = strpbrk(key, " \t");
                if (!sp) {
                    console_write("usage: set <key> <value>\r\n> ");
                    pos = 0;
                    continue;
                }
                *sp = '\0';
                char *value = sp + 1;
                while (*value == ' ' || *value == '\t') value++;

                bool needs_reboot = false;
                bool ok = false;

                xSemaphoreTake(s_cfg_mu, portMAX_DELAY);
                ok = cfg_set_kv(&s_cfg, key, value, &needs_reboot);
                if (ok) {
                    cfg_save_to_nvs(&s_cfg);
                    init_mqtt_topics(); // safe even if mqtt already started
                }
                xSemaphoreGive(s_cfg_mu);

                if (!ok) {
                    console_write("set: invalid key/value\r\n> ");
                } else if (needs_reboot) {
                    console_write("ok (saved). reboot required to apply.\r\n> ");
                } else {
                    console_write("ok (saved).\r\n> ");
                }

                pos = 0;
                continue;
            }

            if (strncmp(p, "log ", 4) == 0) {
                const char *arg1 = p + 4;
                while (*arg1 == ' ' || *arg1 == '\t') arg1++;

                if (strcmp(arg1, "on") == 0) {
                    s_log_enabled = true;
                    log_apply();
                    console_write("log: enabled\r\n> ");
                    pos = 0;
                    continue;
                }
                if (strcmp(arg1, "off") == 0) {
                    s_log_enabled = false;
                    log_apply();
                    console_write("log: disabled\r\n> ");
                    pos = 0;
                    continue;
                }
                if (strncmp(arg1, "level ", 6) == 0) {
                    const char *lvl = arg1 + 6;
                    while (*lvl == ' ' || *lvl == '\t') lvl++;

                    esp_log_level_t parsed;
                    if (!parse_log_level(lvl, &parsed)) {
                        console_write("log: invalid level\r\n> ");
                        pos = 0;
                        continue;
                    }
                    s_log_level = parsed;
                    // keep current enabled/disabled state, just re-apply
                    log_apply();
                    console_write("log: level set\r\n> ");
                    pos = 0;
                    continue;
                }

                console_write("usage: log on|off | log level <level>\r\n> ");
                pos = 0;
                continue;
            }

            console_write("unknown command. try: list|get|set|reboot|factory_reset\r\n> ");
            pos = 0;
            continue;
        }

        // basic line editing
        if (ch == 0x08 || ch == 0x7F) { // backspace
            if (pos > 0) {
                pos--;
                console_write("\b \b");
            }
            continue;
        }

        if (pos + 1 < sizeof(line)) {
            line[pos++] = (char)ch;
            uart_write_bytes(UART_NUM_0, (const char *)&ch, 1); // echo
        }
    }
}
