#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "mqtt_client.h"

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"

//static const char *TAG = "ATC_RAW";

#define MQTT_BROKER_URI "mqtt://88.198.69.184"
#define MQTT_USERNAME "Broker"
#define MQTT_PASSWORD "1234"
#define WIFI_SSID "A1_91627774"
#define WIFI_PASSWORD "XxaRrZZ9" 

static esp_mqtt_client_handle_t mqtt_client;
static bool mqtt_connected;
static int wifi_retry_count;

typedef struct {
    float temperature;
    float humidity;
    uint8_t battery_level;
    uint16_t battery_mv;
} atc_reading_t;

static void print_mac_id(const uint8_t *mac)
{
    printf("MAC ID: %02X:%02X:%02X:%02X:%02X:%02X\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void print_hex_data(const char *label, const uint8_t *data, uint8_t data_len)
{
    printf("%s: ", label);
    for (int i = 0; i < data_len; i++)
    {
        printf("%02X ", data[i]);
    }
    printf("\n");
}

static bool field_has_atc_name(const uint8_t *field_data,
                               uint8_t field_data_len)
{
    return field_data_len >= 3 &&
           field_data[0] == 'A' &&
           field_data[1] == 'T' &&
           field_data[2] == 'C';
}

static bool find_device_name(const uint8_t *data, uint8_t data_len,
                             const uint8_t **name, uint8_t *name_len)
{
    int i = 0;

    while (i < data_len)
    {
        uint8_t field_len = data[i];
        if (field_len == 0)
            break;
        if (i + field_len >= data_len)
            break;

        uint8_t type = data[i + 1];
        const uint8_t *field_data = &data[i + 2];
        uint8_t field_data_len = field_len - 1;

        if (type == 0x08 || type == 0x09)
        {
            *name = field_data;
            *name_len = field_data_len;
            return true;
        }

        i += field_len + 1;
    }

    return false;
}

static bool scan_has_atc_name(const esp_ble_gap_cb_param_t *scan,
                              const uint8_t **name, uint8_t *name_len)
{
    const uint8_t *adv_data = scan->scan_rst.ble_adv;
    const uint8_t *scan_rsp_data = scan->scan_rst.ble_adv +
                                   scan->scan_rst.adv_data_len;

    if (find_device_name(adv_data, scan->scan_rst.adv_data_len,
                         name, name_len) &&
        field_has_atc_name(*name, *name_len))
    {
        return true;
    }

    if (find_device_name(scan_rsp_data, scan->scan_rst.scan_rsp_len,
                         name, name_len) &&
        field_has_atc_name(*name, *name_len))
    {
        return true;
    }

    return false;
}

static void print_device_name(const uint8_t *name, uint8_t name_len)
{
    printf("Device name: %.*s\n", name_len, (const char *)name);
}

static bool parse_atc1441_payload(const uint8_t *data, uint8_t data_len,
                                  atc_reading_t *reading)
{
    if (data_len != 13)
        return false;

    int16_t temp_raw = (int16_t)((uint16_t)data[6] << 8 | data[7]);

    reading->temperature = temp_raw / 10.0f;
    reading->humidity = data[8];
    reading->battery_level = data[9];
    reading->battery_mv = ((uint16_t)data[10] << 8) | data[11];

    return true;
}

static bool parse_pvvx_payload(const uint8_t *data, uint8_t data_len,
                               atc_reading_t *reading)
{
    if (data_len != 15)
        return false;

    int16_t temp_raw = (int16_t)(data[6] | ((uint16_t)data[7] << 8));
    uint16_t hum_raw = data[8] | ((uint16_t)data[9] << 8);

    reading->temperature = temp_raw / 100.0f;
    reading->humidity = hum_raw / 100.0f;
    reading->battery_mv = data[10] | ((uint16_t)data[11] << 8);
    reading->battery_level = data[12];

    return true;
}

static bool parse_atc_adv_data(const uint8_t *adv_data, uint8_t adv_data_len,
                               atc_reading_t *reading)
{
    int i = 0;

    while (i < adv_data_len)
    {
        uint8_t field_len = adv_data[i];
        if (field_len == 0)
            break;
        if (i + field_len >= adv_data_len)
            break;

        uint8_t type = adv_data[i + 1];
        const uint8_t *field_data = &adv_data[i + 2];
        uint8_t field_data_len = field_len - 1;

        if (type == 0x16 && field_data_len >= 2 &&
            field_data[0] == 0x1A && field_data[1] == 0x18)
        {
            const uint8_t *payload = &field_data[2];
            uint8_t payload_len = field_data_len - 2;

            return parse_pvvx_payload(payload, payload_len, reading) ||
                   parse_atc1441_payload(payload, payload_len, reading);
        }

        i += field_len + 1;
    }

    return false;
}

static bool parse_atc_scan_data(const esp_ble_gap_cb_param_t *scan,
                                atc_reading_t *reading)
{
    const uint8_t *adv_data = scan->scan_rst.ble_adv;
    const uint8_t *scan_rsp_data = scan->scan_rst.ble_adv +
                                   scan->scan_rst.adv_data_len;

    return parse_atc_adv_data(adv_data,
                              scan->scan_rst.adv_data_len,
                              reading) ||
           parse_atc_adv_data(scan_rsp_data,
                              scan->scan_rst.scan_rsp_len,
                              reading);
}

static void print_atc_reading(const atc_reading_t *reading, int rssi)
{
    printf("Temperature: %.2f C | Humidity: %.2f %% | Battery: %u %% | Battery voltage: %u mV | RSSI: %d dBm\n",
           reading->temperature,
           reading->humidity,
           reading->battery_level,
           reading->battery_mv,
           rssi);
}

static void mqtt_publish_atc_reading(const uint8_t *name, uint8_t name_len,
                                     const atc_reading_t *reading,
                                     int rssi)
{
    if (!mqtt_connected || mqtt_client == NULL)
    {
        printf("MQTT: not connected, reading not published\n");
        return;
    }

    char topic[64];
    char payload[160];
    int64_t timestamp_ms = esp_timer_get_time() / 1000;

    int topic_len = snprintf(topic, sizeof(topic), "%.*s",
                             name_len, (const char *)name);
    if (topic_len <= 0 || topic_len >= sizeof(topic))
    {
        printf("MQTT: sensor name is too long for topic\n");
        return;
    }

    int payload_len = snprintf(payload, sizeof(payload),
                               "{\"timestamp_ms\":%lld,\"temperature\":%.2f,\"humidity\":%.2f,\"battery\":%u,\"battery_mv\":%u,\"rssi\":%d}",
                               (long long)timestamp_ms,
                               reading->temperature,
                               reading->humidity,
                               reading->battery_level,
                               reading->battery_mv,
                               rssi);
    if (payload_len <= 0 || payload_len >= sizeof(payload))
    {
        printf("MQTT: payload is too long\n");
        return;
    }

    esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
    printf("MQTT publish: topic=%s payload=%s\n", topic, payload);
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)base;
    (void)event_data;

    switch (event_id)
    {
        case MQTT_EVENT_CONNECTED:
            mqtt_connected = true;
            printf("MQTT connected\n");
            break;

        case MQTT_EVENT_DISCONNECTED:
            mqtt_connected = false;
            printf("MQTT disconnected\n");
            break;

        default:
            break;
    }
}

static void start_mqtt(void)
{
    if (mqtt_client != NULL)
        return;

    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
        .credentials.username = MQTT_USERNAME,
        .credentials.authentication.password = MQTT_PASSWORD,
    };

    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(mqtt_client,
                                                   ESP_EVENT_ANY_ID,
                                                   mqtt_event_handler,
                                                   NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(mqtt_client));
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        printf("WiFi STA started, connecting to SSID \"%s\"...\n",
               WIFI_SSID);
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        wifi_event_sta_disconnected_t *event =
            (wifi_event_sta_disconnected_t *)event_data;

        mqtt_connected = false;
        wifi_retry_count++;
        printf("WiFi disconnected: reason=%d, retry=%d\n",
               event->reason, wifi_retry_count);
        esp_wifi_connect();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;

        wifi_retry_count = 0;
        printf("WiFi connected, IP=" IPSTR ", starting MQTT...\n",
               IP2STR(&event->ip_info.ip));
        start_mqtt();
    }
}

static void wifi_init_sta(void)
{
    uint8_t sta_mac[6];

    if (strlen(WIFI_SSID) == 0)
    {
        printf("WiFi config warning: WIFI_SSID is empty\n");
    }
    if (strlen(WIFI_PASSWORD) == 0)
    {
        printf("WiFi config warning: WIFI_PASSWORD is empty\n");
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,
                                               ESP_EVENT_ANY_ID,
                                               wifi_event_handler,
                                               NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,
                                               IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler,
                                               NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASSWORD,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, sta_mac));

    printf("WiFi configured: SSID=\"%s\", password_len=%d, STA MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
           WIFI_SSID,
           strlen(WIFI_PASSWORD),
           sta_mac[0], sta_mac[1], sta_mac[2],
           sta_mac[3], sta_mac[4], sta_mac[5]);

    ESP_ERROR_CHECK(esp_wifi_start());
}

/* -------------------------------------------------------
   GAP callback
--------------------------------------------------------*/
static void gap_cb(esp_gap_ble_cb_event_t event,
                   esp_ble_gap_cb_param_t *param)
{
    switch (event)
    {
        case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
            printf("Scanning started...\n");
            esp_ble_gap_start_scanning(0);
            break;

        case ESP_GAP_BLE_SCAN_RESULT_EVT:
        {
            esp_ble_gap_cb_param_t *scan = param;

            if (scan->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT)
                break;

            const uint8_t *device_name = NULL;
            uint8_t device_name_len = 0;

            if (scan_has_atc_name(scan, &device_name, &device_name_len))
            {
                atc_reading_t reading;

                print_device_name(device_name, device_name_len);
                print_mac_id(scan->scan_rst.bda);
                print_hex_data("ADV DATA",
                               scan->scan_rst.ble_adv,
                               scan->scan_rst.adv_data_len);
                print_hex_data("SCAN RSP",
                               scan->scan_rst.ble_adv +
                               scan->scan_rst.adv_data_len,
                               scan->scan_rst.scan_rsp_len);

                if (parse_atc_scan_data(scan, &reading))
                {
                    print_atc_reading(&reading, scan->scan_rst.rssi);
                    mqtt_publish_atc_reading(device_name,
                                             device_name_len,
                                             &reading,
                                             scan->scan_rst.rssi);
                }
                else
                {
                    printf("ATC DATA: not found in advertisement\n");
                }
            }
            break;
        }

        default:
            break;
    }
}

/* ------------------------------------------------------- */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret)
    {
        nvs_flash_erase();
        nvs_flash_init();
    }

    wifi_init_sta();

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(
        ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg =
        BT_CONTROLLER_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_cb));

    esp_ble_scan_params_t scan_params = {
        .scan_type              = BLE_SCAN_TYPE_ACTIVE,
        .own_addr_type          = BLE_ADDR_TYPE_PUBLIC,
        .scan_filter_policy     = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_interval          = 0x50,
        .scan_window            = 0x50,
        .scan_duplicate         = BLE_SCAN_DUPLICATE_DISABLE
    };

    ESP_ERROR_CHECK(esp_ble_gap_set_scan_params(&scan_params));
}
