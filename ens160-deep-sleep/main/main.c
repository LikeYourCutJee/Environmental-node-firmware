#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_netif_ppp.h"
#include "esp_modem_api.h"
#include "esp_modem_netif.h"
#include "mqtt_client.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_sleep.h"

static void enter_deep_sleep(uint32_t sleep_ms) __attribute__((noreturn));
static void console_window_task(void *arg);
static void publish_telemetry_once_and_sleep(void);

#define WIFI_MAX_RETRY 5

#define MQTT_BROKER_URI_DEFAULT        "mqtt://192.168.68.58"
#define MQTT_TOPIC_JSON_DEFAULT        "esp32/bme280"
#define MQTT_PUBLISH_PERIOD_MS_DEFAULT 5000

#define I2C_PORT                 I2C_NUM_0
#define I2C_SDA_GPIO_DEFAULT     21
#define I2C_SCL_GPIO_DEFAULT     22
#define I2C_FREQ_HZ_DEFAULT      100000

#define MODEM_UART_PORT          UART_NUM_1
#define MODEM_UART_RX_GPIO       16
#define MODEM_UART_TX_GPIO       17
#define MODEM_BAUD_DEFAULT       115200
#define MODEM_APN_DEFAULT        ""

#define ENS160_ADDR0             0x52
#define ENS160_ADDR1             0x53
#define AHT21_ADDR               0x38
#define ENS160_WARMUP_MS_DEFAULT 60000

#define ENS160_REG_PART_ID       0x00
#define ENS160_REG_OPMODE        0x10
#define ENS160_REG_DATA_AQI      0x21
#define ENS160_REG_DATA_TVOC     0x22
#define ENS160_REG_DATA_ECO2     0x24
#define ENS160_OPMODE_RESET      0xF0
#define ENS160_OPMODE_STD        0x02

#define AHT21_CMD_INIT           0xBE
#define AHT21_CMD_TRIGGER        0xAC
#define AHT21_CMD_SOFTRESET      0xBA

static const char *DEVICE_USERNAME_DEFAULT = "000000000000000";

typedef struct {
    char wifi_ssid[33];
    char wifi_pass[65];

    char mqtt_broker_uri[128];
    char mqtt_topic_json[64];
    int32_t mqtt_publish_period_ms;

    int32_t i2c_sda_gpio;
    int32_t i2c_scl_gpio;
    int32_t i2c_freq_hz;

    char device_username[64];

    char modem_apn[64];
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
static bool parse_i32(const char *s, int32_t *out);
static void log_apply(void);
static bool parse_log_level(const char *s, esp_log_level_t *out);

typedef struct {
    float   temperature;
    float   humidity;
    int     aqi;
    int     tvoc_ppb;
    int     eco2_ppm;
    int64_t timestamp_ms;
    bool    valid;
} sensor_snapshot_t;

static sensor_snapshot_t s_last_snapshot = {0};

static const char *TAG = "AHTENS_MQTT";
static bool s_telemetry_log_enabled = false;
static bool s_log_enabled = false;
static esp_log_level_t s_log_level = ESP_LOG_INFO;

static void log_apply(void)
{
    esp_log_level_set("*", s_log_enabled ? s_log_level : ESP_LOG_NONE);
    esp_log_level_set(TAG, s_telemetry_log_enabled ? ESP_LOG_INFO : ESP_LOG_NONE);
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

static EventGroupHandle_t s_net_event_group;
#define NET_CONNECTED_BIT BIT0

static esp_netif_t *s_ppp_netif = NULL;
static esp_modem_dce_t *s_dce = NULL;
static esp_modem_netif_driver_t *s_modem_netif_driver = NULL;

static void ip_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;
    (void)event_data;

    if (!s_net_event_group) return;

    if (event_id == IP_EVENT_PPP_GOT_IP) {
        xEventGroupSetBits(s_net_event_group, NET_CONNECTED_BIT);
        return;
    }
    if (event_id == IP_EVENT_PPP_LOST_IP) {
        xEventGroupClearBits(s_net_event_group, NET_CONNECTED_BIT);
        return;
    }
}

static esp_err_t modem_start_pppos(void)
{
    if (!s_net_event_group) s_net_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_event_handler_instance_t any_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, ESP_EVENT_ANY_ID, &ip_event_handler, NULL, &any_ip));

    esp_netif_config_t ppp_cfg = ESP_NETIF_DEFAULT_PPP();
    s_ppp_netif = esp_netif_new(&ppp_cfg);
    if (!s_ppp_netif) return ESP_FAIL;

    esp_modem_dte_config_t dte_cfg = ESP_MODEM_DTE_DEFAULT_CONFIG();
    dte_cfg.uart_config.port_num = MODEM_UART_PORT;
    dte_cfg.uart_config.baud_rate = MODEM_BAUD_DEFAULT;
    dte_cfg.uart_config.tx_io_num = MODEM_UART_TX_GPIO;
    dte_cfg.uart_config.rx_io_num = MODEM_UART_RX_GPIO;
    dte_cfg.uart_config.rts_io_num = UART_PIN_NO_CHANGE;
    dte_cfg.uart_config.cts_io_num = UART_PIN_NO_CHANGE;
    dte_cfg.uart_config.flow_control = ESP_MODEM_FLOW_CONTROL_NONE;

    esp_modem_dce_config_t dce_cfg = ESP_MODEM_DCE_DEFAULT_CONFIG(s_cfg.modem_apn);
    s_dce = esp_modem_new_dev(ESP_MODEM_DCE_GENERIC, &dte_cfg, &dce_cfg);
    if (!s_dce) return ESP_FAIL;

    s_modem_netif_driver = esp_modem_netif_driver_create(s_dce);
    if (!s_modem_netif_driver) return ESP_FAIL;

    ESP_ERROR_CHECK(esp_netif_attach(s_ppp_netif, esp_modem_netif_driver_attach(s_modem_netif_driver)));

    ESP_ERROR_CHECK(esp_modem_set_mode(s_dce, ESP_MODEM_MODE_DATA));

    return ESP_OK;
}

static void modem_stop_pppos(void)
{
    if (s_dce) {
        (void)esp_modem_set_mode(s_dce, ESP_MODEM_MODE_COMMAND);
    }

    if (s_ppp_netif) {
        esp_netif_action_stop(s_ppp_netif, NULL, 0, NULL);
    }

    if (s_modem_netif_driver) {
        esp_modem_netif_driver_destroy(s_modem_netif_driver);
        s_modem_netif_driver = NULL;
    }

    if (s_dce) {
        esp_modem_destroy(s_dce);
        s_dce = NULL;
    }

    if (s_ppp_netif) {
        esp_netif_destroy(s_ppp_netif);
        s_ppp_netif = NULL;
    }
}

static portMUX_TYPE s_console_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_console_deadline_ms = 0;
static inline void console_deadline_set_ms(int64_t deadline_ms)
{
    portENTER_CRITICAL(&s_console_mux);
    s_console_deadline_ms = deadline_ms;
    portEXIT_CRITICAL(&s_console_mux);
}
static inline int64_t console_deadline_get_ms(void)
{
    int64_t v;
    portENTER_CRITICAL(&s_console_mux);
    v = s_console_deadline_ms;
    portEXIT_CRITICAL(&s_console_mux);
    return v;
}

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

static esp_err_t i2c_write_u8(uint8_t addr, uint8_t reg, uint8_t value)
{
    uint8_t data[2] = { reg, value };
    return i2c_master_write_to_device(I2C_PORT, addr, data, sizeof(data), pdMS_TO_TICKS(200));
}

static esp_err_t i2c_read(uint8_t addr, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_write_read_device(I2C_PORT, addr, &reg, 1, data, len, pdMS_TO_TICKS(200));
}

static bool i2c_probe(uint8_t addr)
{
    if (addr == 0 || addr >= 0x80) return false;

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (!cmd) return false;

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);

    esp_err_t err = i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(200));
    i2c_cmd_link_delete(cmd);
    return (err == ESP_OK);
}

static uint8_t s_ens160_addr = 0;
static const uint8_t s_aht21_addr = AHT21_ADDR;

static int64_t s_ens160_ready_at_ms = 0;
static inline int64_t now_ms(void) { return esp_timer_get_time() / 1000; }
static inline void ens160_set_warmup_deadline(void)
{
    s_ens160_ready_at_ms = now_ms() + (int64_t)ENS160_WARMUP_MS_DEFAULT;
}
static inline bool ens160_is_ready(void)
{
    return (s_ens160_addr != 0) && (s_ens160_ready_at_ms > 0) && (now_ms() >= s_ens160_ready_at_ms);
}

static esp_err_t ens160_detect(void)
{
    if (i2c_probe(ENS160_ADDR0)) s_ens160_addr = ENS160_ADDR0;
    else if (i2c_probe(ENS160_ADDR1)) s_ens160_addr = ENS160_ADDR1;
    else { s_ens160_addr = 0; s_ens160_ready_at_ms = 0; return ESP_FAIL; }

    uint8_t part_id[2] = {0};
    esp_err_t err = i2c_read(s_ens160_addr, ENS160_REG_PART_ID, part_id, sizeof(part_id));
    if (err != ESP_OK) return err;
    return ESP_OK;
}

static esp_err_t ens160_init(void)
{
    esp_err_t err = ens160_detect();
    if (err != ESP_OK) return err;

    (void)i2c_write_u8(s_ens160_addr, ENS160_REG_OPMODE, ENS160_OPMODE_RESET);
    vTaskDelay(pdMS_TO_TICKS(20));

    err = i2c_write_u8(s_ens160_addr, ENS160_REG_OPMODE, ENS160_OPMODE_STD);
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(200));
    ens160_set_warmup_deadline();
    return ESP_OK;
}

static esp_err_t ens160_read(int *aqi, int *tvoc_ppb, int *eco2_ppm)
{
    if (!s_ens160_addr) return ESP_ERR_INVALID_STATE;

    uint8_t aqi_u8 = 0;
    uint8_t tvoc_le[2] = {0};
    uint8_t eco2_le[2] = {0};

    esp_err_t err = i2c_read(s_ens160_addr, ENS160_REG_DATA_AQI, &aqi_u8, 1);
    if (err != ESP_OK) return err;
    err = i2c_read(s_ens160_addr, ENS160_REG_DATA_TVOC, tvoc_le, 2);
    if (err != ESP_OK) return err;
    err = i2c_read(s_ens160_addr, ENS160_REG_DATA_ECO2, eco2_le, 2);
    if (err != ESP_OK) return err;

    if (aqi) *aqi = (int)aqi_u8;
    if (tvoc_ppb) *tvoc_ppb = (int)((uint16_t)tvoc_le[0] | ((uint16_t)tvoc_le[1] << 8));
    if (eco2_ppm) *eco2_ppm = (int)((uint16_t)eco2_le[0] | ((uint16_t)eco2_le[1] << 8));
    return ESP_OK;
}

static esp_err_t aht21_init(void)
{
    if (!i2c_probe(s_aht21_addr)) return ESP_FAIL;

    (void)i2c_master_write_to_device(I2C_PORT, s_aht21_addr, (uint8_t[]){AHT21_CMD_SOFTRESET}, 1, pdMS_TO_TICKS(200));
    vTaskDelay(pdMS_TO_TICKS(20));

    uint8_t init_cmd[3] = { AHT21_CMD_INIT, 0x08, 0x00 };
    esp_err_t err = i2c_master_write_to_device(I2C_PORT, s_aht21_addr, init_cmd, sizeof(init_cmd), pdMS_TO_TICKS(200));
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_OK;
}

static esp_err_t aht21_read(float *temperature_c, float *humidity_pct)
{
    uint8_t trig[3] = { AHT21_CMD_TRIGGER, 0x33, 0x00 };
    esp_err_t err = i2c_master_write_to_device(I2C_PORT, s_aht21_addr, trig, sizeof(trig), pdMS_TO_TICKS(200));
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(80));

    uint8_t data[6] = {0};
    err = i2c_master_read_from_device(I2C_PORT, s_aht21_addr, data, sizeof(data), pdMS_TO_TICKS(200));
    if (err != ESP_OK) return err;

    if (data[0] & 0x80) return ESP_ERR_TIMEOUT;

    uint32_t hum_raw  = ((uint32_t)data[1] << 12) | ((uint32_t)data[2] << 4) | ((uint32_t)(data[3] >> 4));
    uint32_t temp_raw = (((uint32_t)data[3] & 0x0F) << 16) | ((uint32_t)data[4] << 8) | (uint32_t)data[5];

    if (humidity_pct)   *humidity_pct   = ((float)hum_raw  * 100.0f) / 1048576.0f;
    if (temperature_c)  *temperature_c  = ((float)temp_raw * 200.0f) / 1048576.0f - 50.0f;
    return ESP_OK;
}

static void snapshot_update(float t, float h, int aqi, int tvoc, int eco2)
{
    s_last_snapshot.temperature = t;
    s_last_snapshot.humidity = h;
    s_last_snapshot.aqi = aqi;
    s_last_snapshot.tvoc_ppb = tvoc;
    s_last_snapshot.eco2_ppm = eco2;
    s_last_snapshot.timestamp_ms = esp_timer_get_time() / 1000;
    s_last_snapshot.valid = true;
}

static void json_set_f32_or_null(char *dst, size_t dst_sz, bool ok, float v)
{
    if (!dst || dst_sz == 0) return;
    if (!ok) { strncpy(dst, "null", dst_sz); dst[dst_sz - 1] = '\0'; return; }
    snprintf(dst, dst_sz, "%.2f", v);
}
static void json_set_i32_or_null(char *dst, size_t dst_sz, bool ok, int v)
{
    if (!dst || dst_sz == 0) return;
    if (!ok) { strncpy(dst, "null", dst_sz); dst[dst_sz - 1] = '\0'; return; }
    snprintf(dst, dst_sz, "%d", v);
}

static EventGroupHandle_t s_mqtt_event_group;
#define MQTT_CONNECTED_BIT BIT1
static esp_mqtt_client_handle_t s_mqtt = NULL;

static void mqtt_event_handler(void *handler_args, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)event_base;
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch (event->event_id) {
    case MQTT_EVENT_CONNECTED:
        if (s_mqtt_event_group) xEventGroupSetBits(s_mqtt_event_group, MQTT_CONNECTED_BIT);
        break;
    case MQTT_EVENT_DISCONNECTED:
        if (s_mqtt_event_group) xEventGroupClearBits(s_mqtt_event_group, MQTT_CONNECTED_BIT);
        break;
    default:
        break;
    }
}

static void mqtt_start(void)
{
    if (!s_mqtt_event_group) s_mqtt_event_group = xEventGroupCreate();

    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = s_cfg.mqtt_broker_uri,
        .credentials.username = s_cfg.device_username,
    };
    s_mqtt = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(s_mqtt, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(s_mqtt);
}

static void ahtens_mqtt_task(void *pvParameters)
{
    (void)pvParameters;

    xEventGroupWaitBits(s_net_event_group, NET_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    mqtt_start();
    if (s_mqtt_event_group) {
        xEventGroupWaitBits(s_mqtt_event_group, MQTT_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(10000));
    }

    (void)aht21_init();
    (void)ens160_init();

    int64_t next_ens_retry_ms = 0;

    while (1) {
        float t = 0, h = 0;
        int aqi = 0, tvoc = 0, eco2 = 0;

        bool ok_aht = (aht21_read(&t, &h) == ESP_OK);

        bool ok_ens_read = false;
        int64_t tnow_ms = now_ms();

        if (!s_ens160_addr) {
            if (tnow_ms >= next_ens_retry_ms) {
                (void)ens160_init();
                next_ens_retry_ms = tnow_ms + 5000;
            }
        } else {
            if (ens160_read(&aqi, &tvoc, &eco2) == ESP_OK) {
                ok_ens_read = true;
            } else {
                s_ens160_addr = 0;
                s_ens160_ready_at_ms = 0;
            }
        }

        bool ok_ens = ok_ens_read && ens160_is_ready();

        if (ok_aht || ok_ens) {
            if (ok_aht && ok_ens) snapshot_update(t, h, aqi, tvoc, eco2);

            char t_s[24], h_s[24], aqi_s[16], tvoc_s[16], eco2_s[16];
            json_set_f32_or_null(t_s, sizeof(t_s), ok_aht, t);
            json_set_f32_or_null(h_s, sizeof(h_s), ok_aht, h);
            json_set_i32_or_null(aqi_s, sizeof(aqi_s), ok_ens, aqi);
            json_set_i32_or_null(tvoc_s, sizeof(tvoc_s), ok_ens, tvoc);
            json_set_i32_or_null(eco2_s, sizeof(eco2_s), ok_ens, eco2);

            char json[256];
            snprintf(json, sizeof(json),
                     "{\"temperature\":%s,\"humidity\":%s,\"pressure\":null,"
                     "\"aqi\":%s,\"tvoc_ppb\":%s,\"eco2_ppm\":%s}",
                     t_s, h_s, aqi_s, tvoc_s, eco2_s);

            if (s_mqtt) {
                (void)esp_mqtt_client_publish(s_mqtt, s_cfg.mqtt_topic_json, json, 0, 1, 0);
            }
        }

        int32_t delay_ms;
        xSemaphoreTake(s_cfg_mu, portMAX_DELAY);
        delay_ms = s_cfg.mqtt_publish_period_ms;
        xSemaphoreGive(s_cfg_mu);
        if (delay_ms < 200) delay_ms = 200;
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}

static void enter_deep_sleep(uint32_t sleep_ms)
{
    if (sleep_ms < 200) sleep_ms = 200;

    if (s_mqtt) {
        esp_mqtt_client_stop(s_mqtt);
        esp_mqtt_client_destroy(s_mqtt);
        s_mqtt = NULL;
    }
    if (s_mqtt_event_group) {
        vEventGroupDelete(s_mqtt_event_group);
        s_mqtt_event_group = NULL;
    }

    modem_stop_pppos();

    if (s_net_event_group) {
        vEventGroupDelete(s_net_event_group);
        s_net_event_group = NULL;
    }

    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    esp_sleep_enable_timer_wakeup((uint64_t)sleep_ms * 1000ULL);

    vTaskDelay(pdMS_TO_TICKS(50));
    esp_deep_sleep_start();
    while (1) { vTaskDelay(pdMS_TO_TICKS(1000)); }
}

static void publish_telemetry_once_and_sleep(void)
{
    ESP_ERROR_CHECK(modem_start_pppos());
    EventBits_t nb = xEventGroupWaitBits(
        s_net_event_group, NET_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(60000));

    int32_t sleep_ms;
    xSemaphoreTake(s_cfg_mu, portMAX_DELAY);
    sleep_ms = s_cfg.mqtt_publish_period_ms;
    xSemaphoreGive(s_cfg_mu);
    if (sleep_ms < 200) sleep_ms = 200;

    if ((nb & NET_CONNECTED_BIT) == 0) {
        enter_deep_sleep((uint32_t)sleep_ms);
    }

    mqtt_start();
    if (s_mqtt_event_group) {
        EventBits_t mb = xEventGroupWaitBits(
            s_mqtt_event_group, MQTT_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(10000));
        if ((mb & MQTT_CONNECTED_BIT) == 0) {
            enter_deep_sleep((uint32_t)sleep_ms);
        }
    }

    (void)aht21_init();
    (void)ens160_init();

    int64_t start_wait_ms = now_ms();
    while (s_ens160_addr && !ens160_is_ready()) {
        if (now_ms() - start_wait_ms > (ENS160_WARMUP_MS_DEFAULT + 5000)) break;
        vTaskDelay(pdMS_TO_TICKS(250));
    }

    float t = 0.0f, h = 0.0f;
    int aqi = 0, tvoc = 0, eco2 = 0;

    bool ok_aht = (aht21_read(&t, &h) == ESP_OK);
    bool ok_ens_read = (s_ens160_addr != 0) && (ens160_read(&aqi, &tvoc, &eco2) == ESP_OK);
    bool ok_ens = ok_ens_read && ens160_is_ready();

    if (ok_aht || ok_ens) {
        char t_s[24], h_s[24], aqi_s[16], tvoc_s[16], eco2_s[16];
        json_set_f32_or_null(t_s, sizeof(t_s), ok_aht, t);
        json_set_f32_or_null(h_s, sizeof(h_s), ok_aht, h);
        json_set_i32_or_null(aqi_s, sizeof(aqi_s), ok_ens, aqi);
        json_set_i32_or_null(tvoc_s, sizeof(tvoc_s), ok_ens, tvoc);
        json_set_i32_or_null(eco2_s, sizeof(eco2_s), ok_ens, eco2);

        char json[256];
        snprintf(json, sizeof(json),
                 "{\"temperature\":%s,\"humidity\":%s,\"pressure\":null,"
                 "\"aqi\":%s,\"tvoc_ppb\":%s,\"eco2_ppm\":%s}",
                 t_s, h_s, aqi_s, tvoc_s, eco2_s);

        if (s_mqtt) {
            (void)esp_mqtt_client_publish(s_mqtt, s_cfg.mqtt_topic_json, json, 0, 1, 0);
            vTaskDelay(pdMS_TO_TICKS(700));
        }
    }

    enter_deep_sleep((uint32_t)sleep_ms);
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
    if (!s_cfg_mu) return;

    ESP_ERROR_CHECK(nvs_open("cfg", NVS_READWRITE, &s_nvs_cfg));

    cfg_init_defaults(&s_cfg);
    cfg_load_from_nvs(&s_cfg);

    ESP_ERROR_CHECK(i2c_master_init());

    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    bool timer_wakeup = (cause == ESP_SLEEP_WAKEUP_TIMER);

    if (timer_wakeup) {
        publish_telemetry_once_and_sleep();
        return;
    }

    xTaskCreate(&cfg_console_task, "cfg_console", 4096, NULL, 4, NULL);

    int64_t nowms = esp_timer_get_time() / 1000;
    console_deadline_set_ms(nowms + 60 * 1000);
    xTaskCreate(&console_window_task, "console_window", 2048, NULL, 3, NULL);

    ESP_ERROR_CHECK(modem_start_pppos());
    xTaskCreate(&ahtens_mqtt_task, "ahtens_mqtt_task", 4096, NULL, 5, NULL);
}

static void cfg_init_defaults(runtime_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));

    strncpy(cfg->mqtt_broker_uri, MQTT_BROKER_URI_DEFAULT, sizeof(cfg->mqtt_broker_uri) - 1);
    strncpy(cfg->mqtt_topic_json, MQTT_TOPIC_JSON_DEFAULT, sizeof(cfg->mqtt_topic_json) - 1);
    cfg->mqtt_publish_period_ms = MQTT_PUBLISH_PERIOD_MS_DEFAULT;

    cfg->i2c_sda_gpio = I2C_SDA_GPIO_DEFAULT;
    cfg->i2c_scl_gpio = I2C_SCL_GPIO_DEFAULT;
    cfg->i2c_freq_hz  = I2C_FREQ_HZ_DEFAULT;

    strncpy(cfg->device_username, DEVICE_USERNAME_DEFAULT, sizeof(cfg->device_username) - 1);
    strncpy(cfg->modem_apn, MODEM_APN_DEFAULT, sizeof(cfg->modem_apn) - 1);
}

static void cfg_load_from_nvs(runtime_config_t *cfg)
{
    if (!s_nvs_cfg) return;

    size_t len = 0;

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
    len = 0;
    if (nvs_get_str(s_nvs_cfg, "apn", NULL, &len) == ESP_OK && len > 0 && len < sizeof(cfg->modem_apn)) {
        nvs_get_str(s_nvs_cfg, "apn", cfg->modem_apn, &len);
    }

    int32_t v = 0;
    if (nvs_get_i32(s_nvs_cfg, "pub_ms", &v) == ESP_OK) cfg->mqtt_publish_period_ms = v;
    if (nvs_get_i32(s_nvs_cfg, "i2c_sda", &v) == ESP_OK) cfg->i2c_sda_gpio = v;
    if (nvs_get_i32(s_nvs_cfg, "i2c_scl", &v) == ESP_OK) cfg->i2c_scl_gpio = v;
    if (nvs_get_i32(s_nvs_cfg, "i2c_hz", &v)  == ESP_OK) cfg->i2c_freq_hz  = v;
}

static void cfg_save_to_nvs(const runtime_config_t *cfg)
{
    if (!s_nvs_cfg) return;

    nvs_set_str(s_nvs_cfg, "mqtt_uri",  cfg->mqtt_broker_uri);
    nvs_set_str(s_nvs_cfg, "mqtt_topic",cfg->mqtt_topic_json);
    nvs_set_str(s_nvs_cfg, "device",    cfg->device_username);
    nvs_set_str(s_nvs_cfg, "apn",       cfg->modem_apn);

    nvs_set_i32(s_nvs_cfg, "pub_ms",   cfg->mqtt_publish_period_ms);
    nvs_set_i32(s_nvs_cfg, "i2c_sda",  cfg->i2c_sda_gpio);
    nvs_set_i32(s_nvs_cfg, "i2c_scl",  cfg->i2c_scl_gpio);
    nvs_set_i32(s_nvs_cfg, "i2c_hz",   cfg->i2c_freq_hz);

    nvs_commit(s_nvs_cfg);
}

static void cfg_print(const runtime_config_t *cfg)
{
    char buf[512];
    snprintf(buf, sizeof(buf),
             "mqtt_uri=%s\r\n"
             "mqtt_topic=%s\r\n"
             "pub_ms=%d\r\n"
             "i2c_sda=%d\r\n"
             "i2c_scl=%d\r\n"
             "i2c_hz=%d\r\n"
             "device=%s\r\n"
             "apn=%s\r\n",
             cfg->mqtt_broker_uri,
             cfg->mqtt_topic_json,
             (int)cfg->mqtt_publish_period_ms,
             (int)cfg->i2c_sda_gpio,
             (int)cfg->i2c_scl_gpio,
             (int)cfg->i2c_freq_hz,
             cfg->device_username,
             cfg->modem_apn);
    console_write(buf);
}

static bool parse_i32(const char *s, int32_t *out)
{
    if (!s || !*s || !out) return false;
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
    if (strcmp(key, "apn") == 0) {
        strncpy(cfg->modem_apn, value, sizeof(cfg->modem_apn) - 1);
        if (needs_reboot) *needs_reboot = true;
        return true;
    }

    int32_t v = 0;
    if (strcmp(key, "pub_ms") == 0 && parse_i32(value, &v)) { cfg->mqtt_publish_period_ms = v; return true; }
    if (strcmp(key, "i2c_sda") == 0 && parse_i32(value, &v)) { cfg->i2c_sda_gpio = v; if (needs_reboot) *needs_reboot = true; return true; }
    if (strcmp(key, "i2c_scl") == 0 && parse_i32(value, &v)) { cfg->i2c_scl_gpio = v; if (needs_reboot) *needs_reboot = true; return true; }
    if (strcmp(key, "i2c_hz") == 0 && parse_i32(value, &v))  { cfg->i2c_freq_hz  = v; if (needs_reboot) *needs_reboot = true; return true; }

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
        "  console reset\r\n"
        "  log on|off\r\n"
        "  log level none|error|warn|info|debug|verbose\r\n"
        "  telemetry log on|off\r\n"
        "  reboot\r\n"
        "  factory_reset\r\n"
        "Keys: mqtt_uri mqtt_topic pub_ms i2c_sda i2c_scl i2c_hz device apn\r\n\r\n> "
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

        if (ch == '\n') {
            line[pos] = '\0';
            console_write("\r\n");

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
                if (strcmp(key, "mqtt_uri") == 0) { console_write(s_cfg.mqtt_broker_uri); console_write("\r\n"); }
                else if (strcmp(key, "mqtt_topic") == 0) { console_write(s_cfg.mqtt_topic_json); console_write("\r\n"); }
                else if (strcmp(key, "device") == 0) { console_write(s_cfg.device_username); console_write("\r\n"); }
                else if (strcmp(key, "apn") == 0) { console_write(s_cfg.modem_apn); console_write("\r\n"); }
                else { console_write("unknown key\r\n"); }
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
                if (ok) cfg_save_to_nvs(&s_cfg);
                xSemaphoreGive(s_cfg_mu);

                if (!ok) console_write("set: invalid key/value\r\n> ");
                else if (needs_reboot) console_write("ok (saved). reboot required to apply.\r\n> ");
                else console_write("ok (saved).\r\n> ");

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
                    log_apply();
                    console_write("log: level set\r\n> ");
                    pos = 0;
                    continue;
                }

                console_write("usage: log on|off | log level <level>\r\n> ");
                pos = 0;
                continue;
            }

            if (strncmp(p, "telemetry ", 10) == 0) {
                const char *arg1 = p + 10;
                while (*arg1 == ' ' || *arg1 == '\t') arg1++;

                if (strcmp(arg1, "log on") == 0) {
                    s_telemetry_log_enabled = true;
                    log_apply();
                    console_write("telemetry: log enabled\r\n> ");
                    pos = 0;
                    continue;
                }
                if (strcmp(arg1, "log off") == 0) {
                    s_telemetry_log_enabled = false;
                    log_apply();
                    console_write("telemetry: log disabled\r\n> ");
                    pos = 0;
                    continue;
                }

                console_write("usage: telemetry log on|off\r\n> ");
                pos = 0;
                continue;
            }

            if (strcmp(p, "console reset") == 0) {
                int64_t nowms2 = esp_timer_get_time() / 1000;
                console_deadline_set_ms(nowms2 + 60 * 1000);
                console_write("console: window extended (+60s)\r\n> ");
                pos = 0;
                continue;
            }

            console_write("unknown command\r\n> ");
            pos = 0;
            continue;
        }

        if (ch == 0x08 || ch == 0x7F) {
            if (pos > 0) {
                pos--;
                console_write("\b \b");
            }
            continue;
        }

        if (pos + 1 < sizeof(line)) {
            line[pos++] = (char)ch;
            uart_write_bytes(UART_NUM_0, (const char *)&ch, 1);
        }
    }
}
