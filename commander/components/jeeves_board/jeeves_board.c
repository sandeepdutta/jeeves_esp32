/*
 * Jeeves Commander common start-up (lcdwiki 4.0" ESP32-32E module:
 * ST7796S screen, XPT2046 touch, DAC speaker, INMP441 mic, joystick,
 * two buttons). Shared by apps/robot and apps/bringup.
 */
#include "jeeves_board.h"

#include <stdio.h>

#include "audio.h"
#include "battery.h"
#include "appswitch.h"
#include "board.h"
#include "display.h"
#include "power.h"
#include "mic.h"
#include "joystick.h"
#include "buttons.h"
#include "touch_cal.h"
#include "wifi.h"

#include "esp_log.h"
#include "esp_system.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "jeeves";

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

/* After a wake: what the battery did while asleep, shown for a few seconds. */
static void show_sleep_report(void)
{
    power_sleep_report_t r;
    power_get_sleep_report(&r);
    if (!r.valid) {
        return;
    }
    char txt[160];
    if (r.low) {
        snprintf(txt, sizeof(txt), LV_SYMBOL_BATTERY_EMPTY " Battery low: %d.%02d V\n"
                 "Sleep checks stopped. Charge now.",
                 r.min_mv / 1000, (r.min_mv % 1000) / 10);
    } else if (r.checks == 0 || r.last_mv <= 0) {
        return;                         /* woke before the first check */
    } else {
        snprintf(txt, sizeof(txt), "Asleep ~%uh %02um, %u battery check%s\n"
                 "Battery %d.%02d V " LV_SYMBOL_RIGHT " %d.%02d V",
                 r.asleep_min / 60, r.asleep_min % 60, r.checks, r.checks == 1 ? "" : "s",
                 r.start_mv / 1000, (r.start_mv % 1000) / 10,
                 r.last_mv / 1000, (r.last_mv % 1000) / 10);
    }
    lv_obj_t *box = lv_obj_create(lv_layer_top());
    lv_obj_set_size(box, LV_PCT(80), LV_SIZE_CONTENT);
    lv_obj_align(box, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(box, lv_palette_main(r.low ? LV_PALETTE_RED : LV_PALETTE_BLUE_GREY), 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_t *l = lv_label_create(box);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(l);
    lv_obj_delete_delayed(box, r.low ? 15000 : 6000);
    ESP_LOGI(TAG, "while asleep: %s", txt);
}

static void on_calibrated(void)
{
    audio_play_tone(1500, 120);
}

void jeeves_start(const jeeves_start_cfg_t *cfg)
{
    power_early_init();
    nvs_init();
    gpio_basics_init();
    if (buttons_init() != ESP_OK) {
        ESP_LOGE(TAG, "buttons init failed");
    }
    appswitch_log_slots();
    if (cfg->early) {
        cfg->early();
    }
    ESP_ERROR_CHECK(battery_init());
    ESP_ERROR_CHECK(audio_init());
    if (mic_init() != ESP_OK) {
        ESP_LOGE(TAG, "mic init failed");
    }
    if (joystick_init() != ESP_OK) {      /* captures centre: leave the stick alone */
        ESP_LOGE(TAG, "joystick init failed");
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
    cfg->build_ui();
    show_sleep_report();
    if (!have_cal || force_cal) {
        touch_cal_start(on_calibrated);
    }
    lvgl_port_unlock();

#if CONFIG_COMMANDER_WIFI_AUTOSTART && CONFIG_COMMANDER_WIFI_BEFORE_BACKLIGHT
    /* USB-only power: start the radio while the backlight is still off, its
     * start-up surge plus the backlight browns a weak supply out. */
    ESP_ERROR_CHECK(wifi_init());
    vTaskDelay(pdMS_TO_TICKS(2000));
    display_set_brightness(80);
#else
    /* Let LVGL draw the first frame, light the screen, then the radio. */
    vTaskDelay(pdMS_TO_TICKS(150));
    display_set_brightness(80);
#if CONFIG_COMMANDER_WIFI_AUTOSTART
    ESP_ERROR_CHECK(wifi_init());
#endif
#endif
    audio_play_cue(AUDIO_CUE_STARTUP);  /* start-up chime: speaker check */

    power_init();
    xTaskCreate(battery_log_task, "bat_log", 3072, NULL, 2, NULL);
    ESP_LOGI(TAG, "%s up, free heap %u bytes", cfg->name, (unsigned)esp_get_free_heap_size());
}
