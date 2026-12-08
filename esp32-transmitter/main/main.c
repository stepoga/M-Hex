
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"

#include "driver/uart.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"

#define TAG "TX"

#define UART_PORT UART_NUM_0
#define UART_RX_PIN 17
#define UART_BAUD 115200

#define ESPNOW_CHANNEL 1

#define UP    0x10
#define RIGHT 0x20
#define DOWN  0x40
#define LEFT  0x80

#define BUTTONS_RELEASED 0xFF

static const uint8_t broadcast_mac[6] = {
    0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF
};

static void uart_init(void)
{
    uart_config_t config = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(
        uart_param_config(UART_PORT, &config)
    );

    ESP_ERROR_CHECK(
        uart_set_pin(
            UART_PORT,
            UART_PIN_NO_CHANGE,
            UART_RX_PIN,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE
        )
    );

    ESP_ERROR_CHECK(
        uart_driver_install(
            UART_PORT,
            256,    // RX buffer
            0,      // No TX buffer needed
            0,
            NULL,
            0
        )
    );
}

static void wireless_init(void)
{
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {

        ESP_ERROR_CHECK(nvs_flash_erase());

        err = nvs_flash_init();
    }

    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(
        esp_event_loop_create_default()
    );

    wifi_init_config_t cfg =
        WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(
        esp_wifi_init(&cfg)
    );

    ESP_ERROR_CHECK(
        esp_wifi_set_mode(WIFI_MODE_STA)
    );

    ESP_ERROR_CHECK(
        esp_wifi_start()
    );

    ESP_ERROR_CHECK(
        esp_wifi_set_channel(
            ESPNOW_CHANNEL,
            WIFI_SECOND_CHAN_NONE
        )
    );

    ESP_ERROR_CHECK(
        esp_now_init()
    );

    esp_now_peer_info_t peer = {0};

    memcpy(
        peer.peer_addr,
        broadcast_mac,
        sizeof(broadcast_mac)
    );

    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    ESP_ERROR_CHECK(
        esp_now_add_peer(&peer)
    );
}

void app_main(void)
{
    uart_init();
    wireless_init();

    ESP_LOGI(TAG, "UART -> ESP-NOW transmitter ready");

    uint8_t buttons = BUTTONS_RELEASED;
    uint8_t previous_buttons = BUTTONS_RELEASED;

    TickType_t last_received = xTaskGetTickCount();

    while (1) {
        uint8_t received;

        int len = uart_read_bytes(
            UART_PORT,
            &received,
            1,
            pdMS_TO_TICKS(20)
        );

            ESP_LOGI(
                TAG,
                "Received: 0x%02X",
                received
            );

        if (len == 1) {
            buttons = received;
            last_received = xTaskGetTickCount();
        }

        if ((xTaskGetTickCount() - last_received) >
            pdMS_TO_TICKS(100)) {

            buttons = BUTTONS_RELEASED;
        }

        esp_err_t err = esp_now_send(
            broadcast_mac,
            &buttons,
            sizeof(buttons)
        );

        if (err != ESP_OK) {
            ESP_LOGW(
                TAG,
                "ESP-NOW send failed: %s",
                esp_err_to_name(err)
            );
        }

        if (buttons != previous_buttons) {
            ESP_LOGI(
                TAG,
                "Buttons: 0x%02X",
                buttons
            );

            ESP_LOGI(
                TAG,
                "UP=%d RIGHT=%d DOWN=%d LEFT=%d",
                !(buttons & UP),
                !(buttons & RIGHT),
                !(buttons & DOWN),
                !(buttons & LEFT)
            );

            previous_buttons = buttons;
        }
    }
}
