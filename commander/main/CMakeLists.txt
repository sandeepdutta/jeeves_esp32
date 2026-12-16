idf_component_register(
    SRCS "main.c" "display.c" "touch_cal.c" "audio.c" "battery.c" "ui.c" "wifi.c" "power.c" "mic.c" "adc1.c" "joystick.c" "buttons.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_dac esp_driver_i2s esp_driver_gpio esp_driver_ledc esp_driver_spi
                  esp_lcd esp_adc esp_timer nvs_flash spi_flash
                  esp_wifi esp_netif esp_event
)
