#include <stdio.h>
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "hal/gpio_types.h"
#include "hal/spi_types.h"
#include "sdkconfig.h"

#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"

static const char *TAG = "example";

/* Use project configuration menu (idf.py menuconfig) to choose the GPIO to blink,
   or you can edit the following line and set a number here.
*/
#define BLINK_GPIO 15

#define CLOCK_GPIO 18
#define CLOCK_FREQ 250000

#define PIN_MISO 20
#define PIN_MOSI 18
#define PIN_CLK  19
#define PIN_CS   17

#define UP    0x10
#define RIGHT 0x20
#define DOWN  0x40
#define LEFT  0x80

#define SPI_FREQ 250000


#define ESPNOW_CHANNEL 1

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
}

static spi_device_handle_t ps2_spi;

static esp_err_t ps2_read(uint8_t *rx) {
    uint8_t tx[] = {
        0x01, 0x42, 0x00,
        0x00, 0x00, 0x00,
        0x00, 0x00, 0x00
    };

    spi_transaction_t trans = {
        .length = sizeof(tx) * 8,
        .tx_buffer = tx,
        .rx_buffer = rx
    };

    return spi_device_polling_transmit(ps2_spi, &trans);
}

static const uint8_t broadcast_mac[6] = {
    0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF
};

void app_main(void)
{
    wireless_init();

    esp_now_peer_info_t peer = {0};

    memcpy(peer.peer_addr, broadcast_mac, 6);
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    uint16_t sequence = 0;

    ESP_ERROR_CHECK(esp_now_add_peer(&peer));


    spi_bus_config_t bus_cfg = {
        .miso_io_num = PIN_MISO,
        .mosi_io_num = PIN_MOSI,
        .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_DISABLED));

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = SPI_FREQ,
        .mode = 3,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .flags = SPI_DEVICE_BIT_LSBFIRST
    };

    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev_cfg, &ps2_spi));

    vTaskDelay(pdMS_TO_TICKS(500));

    while (1) {
        uint8_t rx[9] = {0};

        ESP_ERROR_CHECK(ps2_read(rx));

        ESP_LOGI("PS2", "%02X %02X %02X %02X %02X %02X %02X %02X %02X", rx[0], rx[1], rx[2], rx[3], rx[4], rx[5], rx[6], rx[7], rx[8]);

        uint8_t dpad = rx[3];
        bool up    = !(dpad & UP);
        bool right = !(dpad & RIGHT);
        bool down  = !(dpad & DOWN);
        bool left  = !(dpad & LEFT);

        ESP_LOGI("DPAD", "up=%d right=%d down=%d left=%d", up, right, down, left);

        esp_err_t err = esp_now_send(
            broadcast_mac,
            (const uint8_t *)&dpad,
            sizeof(dpad));

        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "Send failed: %s",
                     esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}