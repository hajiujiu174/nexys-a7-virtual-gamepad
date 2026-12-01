#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_hidd.h"
#include "esp_hidd_gatts.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "gamepad_frame.h"

#define DEVICE_NAME "Nexys A7 Gamepad"
#define PAD_REPORT_ID 1
#define FPGA_UART UART_NUM_1
#define INPUT_TIMEOUT_US 250000

static const char *TAG = "nexys_gamepad";
static esp_hidd_dev_t *hid_device;
static atomic_bool encrypted_link;

// Generic Desktop Gamepad with signed X/Y and five buttons.
static const uint8_t report_descriptor[] = {
    0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x85, PAD_REPORT_ID,
    0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f,
    0x75, 0x08, 0x95, 0x02, 0x81, 0x02,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x05, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x05, 0x81, 0x02,
    0x75, 0x01, 0x95, 0x03, 0x81, 0x03, 0xc0,
};
static esp_hid_raw_report_map_t report_map = {
    .data = report_descriptor,
    .len = sizeof(report_descriptor),
};
static const esp_hid_device_config_t hid_config = {
    .version = 0x0100,
    .device_name = DEVICE_NAME,
    .manufacturer_name = "FPGA Lab",
    .serial_number = "A7-HID",
    .report_maps = &report_map,
    .report_maps_len = 1,
};

// Flags, HID Service UUID, Gamepad appearance and complete local name.
static uint8_t advertisement[] = "\x02\x01\x06" "\x03\x03\x12\x18"
                                 "\x03\x19\xc4\x03" "\x11\x09" DEVICE_NAME;
_Static_assert(sizeof(DEVICE_NAME) == 17, "Update the advertisement name length");
_Static_assert(sizeof(hid_gamepad_report_t) == 3, "Unexpected HID report size");

static esp_ble_adv_params_t adv_params = {
    .adv_int_min = 0x0030,
    .adv_int_max = 0x0060,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static void gap_event(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
        case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
            if (param->adv_data_raw_cmpl.status == ESP_BT_STATUS_SUCCESS) {
                ESP_ERROR_CHECK(esp_ble_gap_start_advertising(&adv_params));
            }
            break;
        case ESP_GAP_BLE_SEC_REQ_EVT:
            esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
            break;
        case ESP_GAP_BLE_AUTH_CMPL_EVT:
            atomic_store(&encrypted_link, param->ble_security.auth_cmpl.success);
            ESP_LOGI(TAG, "Pairing/encryption %s", atomic_load(&encrypted_link) ? "ready" : "failed");
            break;
        default:
            break;
    }
}

static void hid_event(void *ctx, esp_event_base_t base, int32_t event, void *data)
{
    if (event == ESP_HIDD_START_EVENT) {
        ESP_ERROR_CHECK(esp_ble_gap_config_adv_data_raw(advertisement, sizeof(advertisement) - 1));
    } else if (event == ESP_HIDD_DISCONNECT_EVENT) {
        atomic_store(&encrypted_link, false);
        ESP_ERROR_CHECK(esp_ble_gap_start_advertising(&adv_params));
    }
}

static void gamepad_uart_task(void *ctx)
{
    gamepad_frame_parser_t parser = {0};
    hid_gamepad_report_t latest = {0}, sent = {0};
    int64_t last_frame = 0;
    int64_t last_report = 0;
    bool sent_valid = false;
    uint8_t bytes[96];

    for (;;) {
        int length = uart_read_bytes(FPGA_UART, bytes, sizeof(bytes), pdMS_TO_TICKS(10));
        for (int i = 0; i < length; ++i) {
            if (gamepad_frame_feed(&parser, bytes[i], &latest)) {
                last_frame = esp_timer_get_time();
            }
        }

        if (!atomic_load(&encrypted_link)) {
            sent_valid = false;
            continue;
        }

        int64_t now = esp_timer_get_time();
        hid_gamepad_report_t current = {0};
        if (last_frame && now - last_frame < INPUT_TIMEOUT_US) {
            current = latest;
        }
        // Refresh stable input after the host enables notifications.
        if (!sent_valid || now - last_report >= INPUT_TIMEOUT_US ||
            memcmp(&current, &sent, sizeof(current)) != 0) {
            if (esp_hidd_dev_input_set(hid_device, 0, PAD_REPORT_ID,
                                      (uint8_t *)&current, sizeof(current)) == ESP_OK) {
                sent = current;
                sent_valid = true;
                last_report = now;
            }
        }
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());

    const uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(FPGA_UART, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(FPGA_UART, UART_PIN_NO_CHANGE, CONFIG_FPGA_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(FPGA_UART, 512, 0, 0, NULL, 0));

    esp_bt_controller_config_t controller = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&controller));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event));
    ESP_ERROR_CHECK(esp_ble_gap_set_device_name(DEVICE_NAME));

    uint8_t auth = ESP_LE_AUTH_REQ_SC_BOND;
    uint8_t capability = ESP_IO_CAP_NONE;
    uint8_t keys = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth, 1));
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &capability, 1));
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &keys, 1));
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &keys, 1));

    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(esp_hidd_gatts_event_handler));
    ESP_ERROR_CHECK(esp_hidd_dev_init(&hid_config, ESP_HID_TRANSPORT_BLE, hid_event, &hid_device));
    ESP_ERROR_CHECK(esp_hidd_dev_battery_set(hid_device, 100));
    if (xTaskCreate(gamepad_uart_task, "fpga_uart", 4096, NULL, 5, NULL) != pdPASS) {
        abort();
    }
    ESP_LOGI(TAG, "FPGA UART RX GPIO %d, 115200 baud", CONFIG_FPGA_UART_RX_GPIO);
}
