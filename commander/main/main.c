/*
 * Commander - hardware bring-up firmware for the lcdwiki 4.0" ESP32-32E
 * display module: ST7796S screen, XPT2046 touch and DAC speaker.
 */
#include "audio.h"
#include "battery.h"
#include "board.h"
#include "display.h"
#include "power.h"
#include "mic.h"
#include "joystick.h"
#include "buttons.h"
#include "touch_cal.h"
#include "ui.h"
#include "wifi.h"

#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "commander";

static void nvs_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

static void gpio_basics_init(void)
{
    /* RGB LED is common-anode: drive high = off */
    const gpio_config_t led = {
        .pin_bit_mask = (1ULL << BOARD_LED_R) | (1ULL << BOARD_LED_G) | (1ULL << BOARD_LED_B),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led));
    gpio_set_level(BOARD_LED_R, 1);
    gpio_set_level(BOARD_LED_G, 1);
    gpio_set_level(BOARD_LED_B, 1);

    const gpio_config_t boot = {
        .pin_bit_mask = 1ULL << BOARD_BOOT_BTN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&boot));
}

/* Log battery pin voltage every 10 s; a rising trend on USB means charging. */
static void battery_log_task(void *arg)
{
    (void)arg;
    while (true) {
        int mv = battery_pin_mv();
        ESP_LOGI("battery", "IO34 %d mV, battery ~%d mV (assuming 1:%d divider)",
                 mv, mv * BATTERY_DIVIDER, BATTERY_DIVIDER);
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

static void on_calibrated(void)
{
    audio_play_tone(1500, 120);
}

void app_main(void)
{
    power_early_init();
    nvs_init();
    gpio_basics_init();
    ESP_ERROR_CHECK(battery_init());
    ESP_ERROR_CHECK(audio_init());
    if (mic_init() != ESP_OK) {
        ESP_LOGE(TAG, "mic init failed");
    }
    if (joystick_init() != ESP_OK) {      /* captures centre: leave the stick alone */
        ESP_LOGE(TAG, "joystick init failed");
    }
    if (buttons_init() != ESP_OK) {
        ESP_LOGE(TAG, "buttons init failed");
    }
    ESP_ERROR_CHECK(display_init());

    bool have_cal = touch_cal_load();
    /* Hold BOOT at reset to recalibrate; not on a BOOT wake from sleep,
     * where the button is still down. */
    bool force_cal = !power_woke_from_sleep() && gpio_get_level(BOARD_BOOT_BTN) == 0;
    if (force_cal) {
        ESP_LOGI(TAG, "BOOT held: forcing touch calibration");
    }

    lvgl_port_lock(0);
    lv_display_rotation_t rot = LV_DISPLAY_ROTATION_0;
#if CONFIG_COMMANDER_ROTATION_90
    rot = LV_DISPLAY_ROTATION_90;
#elif CONFIG_COMMANDER_ROTATION_180
    rot = LV_DISPLAY_ROTATION_180;
#elif CONFIG_COMMANDER_ROTATION_270
    rot = LV_DISPLAY_ROTATION_270;
#endif
    lv_display_set_rotation(display_get(), rot);
    ui_create();
    if (!have_cal || force_cal) {
        touch_cal_start(on_calibrated);
    }
    lvgl_port_unlock();

#if CONFIG_COMMANDER_WIFI_AUTOSTART
    /* Start the radio while the backlight is still off: on weak USB power
     * its start-up surge plus the backlight browns the board out. */
    ESP_ERROR_CHECK(wifi_init());
    vTaskDelay(pdMS_TO_TICKS(2000));
#else
    /* Let LVGL draw the first frame before lighting the backlight. */
    vTaskDelay(pdMS_TO_TICKS(150));
#endif
    display_set_brightness(80);
    audio_play_sweep(400, 1600, 250);   /* start-up chirp: speaker check */

    power_init();
    xTaskCreate(battery_log_task, "bat_log", 3072, NULL, 2, NULL);
    ESP_LOGI(TAG, "up, free heap %u bytes", (unsigned)esp_get_free_heap_size());
}
