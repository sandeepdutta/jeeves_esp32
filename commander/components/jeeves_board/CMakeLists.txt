# Shared Jeeves Commander board support: used by apps/robot and apps/bringup.
idf_component_register(
    SRCS "jeeves_board.c" "appswitch.c" "battery_indicator.c" "wifi_icon.c" "logo.c"
         "display.c" "touch_cal.c" "audio.c" "battery.c" "wifi.c" "power.c"
         "mic.c" "adc1.c" "joystick.c" "buttons.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio
    PRIV_REQUIRES esp_driver_dac esp_driver_i2s esp_driver_ledc esp_driver_spi
                  esp_lcd esp_adc esp_timer nvs_flash spi_flash app_update
                  esp_wifi esp_netif esp_event
)
