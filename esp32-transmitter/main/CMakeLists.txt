idf_component_register(SRCS "main.c"
                    REQUIRES 
                        esp_driver_spi 
                        esp_driver_gpio
                        esp_wifi
                        esp_netif
                        esp_event
                        nvs_flash
                        esp_driver_uart
                    INCLUDE_DIRS ".")