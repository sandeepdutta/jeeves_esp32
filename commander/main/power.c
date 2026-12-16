#include "power.h"

#include "audio.h"
#include "board.h"
#include "display.h"
#include "wifi.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "power";

#define POLL_MS          100
#define LONG_PRESS_MS    1500
#define RELEASE_WAIT_MS  3000

/* Pins held at a fixed level through deep sleep (otherwise they float). */
static const struct {
    gpio_num_t pin;
    int level;
} HOLD_PINS[] = {
    { BOARD_AMP_EN, 1 },    /* amp shut down */
    { BOARD_LCD_BL, 0 },    /* backlight off */
    { BOARD_LCD_CS, 1 },    /* LCD deselected */
    { BOARD_TOUCH_CS, 1 },  /* touch deselected */
    { BOARD_LED_R, 1 },     /* LEDs off (common anode) */
    { BOARD_LED_G, 1 },
    { BOARD_LED_B, 1 },
};

static TaskHandle_t s_task;
static bool s_woke;

void power_early_init(void)
{
    for (size_t i = 0; i < sizeof(HOLD_PINS) / sizeof(HOLD_PINS[0]); i++) {
        gpio_hold_dis(HOLD_PINS[i].pin);
    }
    gpio_deep_sleep_hold_dis();
    /* The wake pin is left in RTC mode; hand it back to the digital GPIO. */
    rtc_gpio_deinit(BOARD_BOOT_BTN);
    rtc_gpio_deinit(BOARD_BTN1);

    uint32_t causes = esp_sleep_get_wakeup_causes();
    s_woke = esp_reset_reason() == ESP_RST_DEEPSLEEP;
    if (causes & BIT(ESP_SLEEP_WAKEUP_EXT0)) {
        ESP_LOGI(TAG, "woke from deep sleep: BOOT button");
    } else if (causes & BIT(ESP_SLEEP_WAKEUP_EXT1)) {
        ESP_LOGI(TAG, "woke from deep sleep: button 1 (IO%d)", BOARD_BTN1);
    } else if (s_woke) {
        ESP_LOGI(TAG, "woke from deep sleep: causes 0x%lx", (unsigned long)causes);
    }
}

bool power_woke_from_sleep(void)
{
    return s_woke;
}

static bool wait_high(gpio_num_t pin, int timeout_ms)
{
    for (int t = 0; t < timeout_ms; t += 20) {
        if (gpio_get_level(pin)) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return gpio_get_level(pin);
}

static void sleep_now(void)
{
    ESP_LOGI(TAG, "going to deep sleep");
    audio_stop();
    wifi_stop();

    /* Hold the LVGL lock for good: no more flushes or touch reads. */
    lvgl_port_lock(0);
    display_sleep();   /* backlight off, LCD and touch controllers powered down */

    /* A held wake button would wake us straight away. */
    bool boot_ok = wait_high(BOARD_BOOT_BTN, RELEASE_WAIT_MS);
    bool btn1_ok = wait_high(BOARD_BTN1, RELEASE_WAIT_MS);

    for (size_t i = 0; i < sizeof(HOLD_PINS) / sizeof(HOLD_PINS[0]); i++) {
        gpio_reset_pin(HOLD_PINS[i].pin);
        gpio_set_direction(HOLD_PINS[i].pin, GPIO_MODE_OUTPUT);
        gpio_set_level(HOLD_PINS[i].pin, HOLD_PINS[i].level);
        gpio_hold_en(HOLD_PINS[i].pin);
    }
    gpio_deep_sleep_hold_en();
    /* Known leak: GPIO16/17 (green/blue LED) sit on the VDD_SDIO rail,
     * which IDF always powers down in deep sleep (esp_sleep_pd_config
     * can't keep it on). The hold can't drive them, so the green LED
     * glows faintly through the unpowered pad. Hardware fix only. */

    /*
     * Wake on BOOT (ext0) or button 1 on IO25 (ext1). Touch wake (XPT2046 PENIRQ on IO36) was tried but
     * the line never read high with the panel released: IO36 has no
     * internal pull-up and the board seems to lack an external one.
     */
    /* RTC pull-ups only work while the RTC peripherals stay powered. */
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    if (boot_ok) {
        esp_sleep_enable_ext0_wakeup(BOARD_BOOT_BTN, 0);
        rtc_gpio_pullup_en(BOARD_BOOT_BTN);
    }
    if (btn1_ok) {
        /* One pin, so "all low" just means "button 1 pressed". */
        esp_sleep_enable_ext1_wakeup_io(1ULL << BOARD_BTN1, ESP_EXT1_WAKEUP_ALL_LOW);
        rtc_gpio_pullup_en(BOARD_BTN1);
        rtc_gpio_pulldown_dis(BOARD_BTN1);
    }
    if (boot_ok || btn1_ok) {
        ESP_LOGI(TAG, "wake on:%s%s", boot_ok ? " BOOT" : "", btn1_ok ? " button 1" : "");
    } else {
        ESP_LOGW(TAG, "wake buttons still held: sleeping 10 s instead");
        esp_sleep_enable_timer_wakeup(10ULL * 1000 * 1000);
    }
    vTaskDelay(pdMS_TO_TICKS(20));   /* let the log drain */
    esp_deep_sleep_start();
}

static void power_task(void *arg)
{
    (void)arg;
    int held_ms = 0;
    /* After a BOOT wake the button is probably still down: ignore it
     * until it has been released once. */
    bool armed = gpio_get_level(BOARD_BOOT_BTN) == 1;

    while (true) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(POLL_MS))) {
            sleep_now();
        }

        if (gpio_get_level(BOARD_BOOT_BTN) == 0) {
            held_ms += POLL_MS;
            if (armed && held_ms >= LONG_PRESS_MS) {
                ESP_LOGI(TAG, "BOOT long-press");
                sleep_now();
            }
        } else {
            held_ms = 0;
            armed = true;
        }

#if CONFIG_COMMANDER_AUTO_SLEEP_MIN > 0
        uint32_t idle_ms = 0;
        if (lvgl_port_lock(POLL_MS)) {
            idle_ms = lv_display_get_inactive_time(display_get());
            lvgl_port_unlock();
        }
        if (idle_ms >= CONFIG_COMMANDER_AUTO_SLEEP_MIN * 60000u && !audio_is_playing()) {
            ESP_LOGI(TAG, "no touch for %d min", CONFIG_COMMANDER_AUTO_SLEEP_MIN);
            sleep_now();
        }
#endif
    }
}

void power_init(void)
{
    xTaskCreate(power_task, "power", 3072, NULL, 3, &s_task);
}

void power_request_sleep(void)
{
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}
