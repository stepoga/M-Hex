#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_log.h"

#include "driver/uart.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ESPNOW_CHANNEL 1
#define TAG "RX"

// UART configuration
#define UART_PORT UART_NUM_1
#define UART_TX_PIN 4
#define UART_BAUD_RATE 115200

// D-pad masks
#define UP    0x10
#define RIGHT 0x20
#define DOWN  0x40
#define LEFT  0x80

#define BUTTONS_RELEASED 0xFE

static portMUX_TYPE state_lock =
    portMUX_INITIALIZER_UNLOCKED;

static uint8_t latest_buttons = BUTTONS_RELEASED;

static TickType_t last_received = 0;
static bool connected = false;

static void uart_init(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(
        uart_param_config(UART_PORT, &uart_cfg)
    );

    // ESP-IDF 6.x pin configuration
    ESP_ERROR_CHECK(
        uart_set_pin(
            UART_PORT,
            UART_TX_PIN,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE
        )
    );

    ESP_ERROR_CHECK(
        uart_driver_install(
            UART_PORT,
            256,
            256,
            0,
            NULL,
            0
        )
    );
}

static void on_receive(
    const esp_now_recv_info_t *info,
    const uint8_t *data,
    int len)
{
    (void)info;

    if (len != sizeof(uint8_t))
        return;

    uint8_t buttons;
    memcpy(&buttons, data, sizeof(buttons));

    portENTER_CRITICAL(&state_lock);

    latest_buttons = buttons;
    last_received = xTaskGetTickCount();
    connected = true;

    portEXIT_CRITICAL(&state_lock);
}

void app_main(void)
{
    uart_init();

    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_wifi_set_channel(
        ESPNOW_CHANNEL,
        WIFI_SECOND_CHAN_NONE
    ));

    ESP_ERROR_CHECK(esp_now_init());

    ESP_ERROR_CHECK(
        esp_now_register_recv_cb(on_receive)
    );

    uint8_t previous_buttons = BUTTONS_RELEASED;

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        uint8_t buttons;
        TickType_t timestamp;
        bool has_packet;

        portENTER_CRITICAL(&state_lock);

        buttons = latest_buttons;
        timestamp = last_received;
        has_packet = connected;

        portEXIT_CRITICAL(&state_lock);

        // Release buttons on connection loss
        if (!has_packet ||
            (xTaskGetTickCount() - timestamp) >
                pdMS_TO_TICKS(200)) {
            buttons = BUTTONS_RELEASED;
        }

        // Transmit one raw byte over UART
        uart_write_bytes(
            UART_PORT,
            (const char *)&buttons,
            sizeof(buttons)
        );

        // Log changes only
        if (buttons != previous_buttons) {
            ESP_LOGI(TAG, "Buttons: 0x%02X", buttons);

            if (!(buttons & UP))
                ESP_LOGI(TAG, "UP");

            if (!(buttons & DOWN))
                ESP_LOGI(TAG, "DOWN");

            if (!(buttons & LEFT))
                ESP_LOGI(TAG, "LEFT");

            if (!(buttons & RIGHT))
                ESP_LOGI(TAG, "RIGHT");

            previous_buttons = buttons;
        }

        // Target 100 Hz updates
        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(10)
        );
    }
}