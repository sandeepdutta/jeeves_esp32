#include <inttypes.h>
#include "power.h"

#include "appswitch.h"
#include "audio.h"
#include "battery.h"
#include "board.h"
#include "display.h"
#include "wifi.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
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

/* Battery watch state; RTC slow memory survives deep sleep. */
#define MON_MAGIC  0x4A454556u
#define CHECK_MIN  CONFIG_COMMANDER_SLEEP_BATTERY_CHECK_MIN
typedef struct {
    uint32_t magic;
    bool monitoring;       /* asleep with battery checks armed */
    bool low;              /* checks stopped on low battery */
    int start_mv, last_mv, min_mv;
    uint32_t checks;
} sleep_mon_t;
static RTC_DATA_ATTR sleep_mon_t s_mon;
static power_sleep_report_t s_report;
static volatile uint32_t s_activity_ms;     /* esp_timer ms of last non-touch use */

static int battery_mv_now(void)
{
    if (battery_init() != ESP_OK) {
        return -1;
    }
    int pin = battery_pin_mv();
    return pin < 0 ? -1 : pin * BATTERY_DIVIDER;
}

/* Arm the wake sources and sleep. Pin holds must already be in place. */
static void arm_and_sleep(bool boot, bool btn1, uint64_t timer_us)
{
    /* RTC pull-ups only work while the RTC peripherals stay powered. */
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    if (boot) {
        esp_sleep_enable_ext0_wakeup(BOARD_BOOT_BTN, 0);
        rtc_gpio_pullup_en(BOARD_BOOT_BTN);
    }
    if (btn1) {
        /* One pin, so "all low" just means "button 1 pressed". */
        esp_sleep_enable_ext1_wakeup_io(1ULL << BOARD_BTN1, ESP_EXT1_WAKEUP_ALL_LOW);
        rtc_gpio_pullup_en(BOARD_BTN1);
        rtc_gpio_pulldown_dis(BOARD_BTN1);
    }
    if (timer_us) {
        esp_sleep_enable_timer_wakeup(timer_us);
    }
    gpio_deep_sleep_hold_en();
    esp_deep_sleep_start();
}

/* Timer wake while asleep: read the battery and go straight back to sleep.
 * Runs before anything else, with the sleep pin holds still in place. */
static void sleep_battery_check(void)
{
    int mv = battery_mv_now();
    s_mon.checks++;
    if (mv > 0) {
        s_mon.last_mv = mv;
        if (s_mon.min_mv == 0 || mv < s_mon.min_mv) {
            s_mon.min_mv = mv;
        }
    }
    bool low = mv > 0 && mv < CONFIG_COMMANDER_BATTERY_LOW_MV;
    ESP_LOGI(TAG, "sleep battery check %" PRIu32 ": %d mV%s", s_mon.checks, mv,
             low ? " LOW: checks stopped, waiting for a button" : "");
    if (low) {
        s_mon.low = true;
        s_mon.monitoring = false;
    }
    arm_and_sleep(true, true, low ? 0 : (uint64_t)CHECK_MIN * 60 * 1000000);
}

void power_early_init(void)
{
    const bool deep = esp_reset_reason() == ESP_RST_DEEPSLEEP;
    const bool mon_ok = deep && s_mon.magic == MON_MAGIC;
    if (mon_ok && s_mon.monitoring &&
        (esp_sleep_get_wakeup_causes() & BIT(ESP_SLEEP_WAKEUP_TIMER))) {
        sleep_battery_check();          /* does not return */
    }
    if (mon_ok && (s_mon.monitoring || s_mon.low)) {
        s_report = (power_sleep_report_t){
            .valid = true,
            .low = s_mon.low,
            .start_mv = s_mon.start_mv,
            .last_mv = s_mon.last_mv,
            .min_mv = s_mon.min_mv,
            .checks = s_mon.checks,
            .asleep_min = s_mon.checks * CHECK_MIN,
        };
    }
    s_mon = (sleep_mon_t){ .magic = MON_MAGIC };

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
    } else if (causes & BIT(ESP_SLEEP_WAKEUP_TIMER)) {
        ESP_LOGI(TAG, "woke from deep sleep: timer");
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
    s_mon = (sleep_mon_t){ .magic = MON_MAGIC, .start_mv = battery_mv_now() };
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
    uint64_t timer_us = 0;
    if (!boot_ok && !btn1_ok) {
        ESP_LOGW(TAG, "wake buttons still held: checking again in 10 s");
        timer_us = 10ULL * 1000 * 1000;
        s_mon.monitoring = true;
    } else if (CHECK_MIN > 0) {
        timer_us = (uint64_t)CHECK_MIN * 60 * 1000000;
        s_mon.monitoring = true;
    }
    ESP_LOGI(TAG, "wake on:%s%s; battery %d mV, checks every %d min",
             boot_ok ? " BOOT" : "", btn1_ok ? " button 1" : "", s_mon.start_mv, CHECK_MIN);
    /* Wake into this same app, even the one-session bring-up app. */
    appswitch_keep_across_sleep();
    vTaskDelay(pdMS_TO_TICKS(20));   /* let the log drain */
    /* A button still held isn't armed now (it would wake us at once);
     * the first battery check re-arms both. */
    arm_and_sleep(boot_ok, btn1_ok, timer_us);
}

static void power_task(void *arg)
{
    (void)arg;
    /* Long-press either "power" button to sleep: BOOT (inside the case) or
     * button 1 (outside). After a wake the button is probably still down:
     * ignore each one until it has been released once. */
    static const struct { gpio_num_t pin; const char *name; } BTN[] = {
        { BOARD_BOOT_BTN, "BOOT" },
        { BOARD_BTN1, "button 1" },
    };
    int held_ms[2] = { 0, 0 };
    bool armed[2];
    for (int b = 0; b < 2; b++) {
        armed[b] = gpio_get_level(BTN[b].pin) == 1;
    }

    while (true) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(POLL_MS))) {
            sleep_now();
        }

        for (int b = 0; b < 2; b++) {
            if (gpio_get_level(BTN[b].pin) == 0) {
                held_ms[b] += POLL_MS;
                if (armed[b] && held_ms[b] >= LONG_PRESS_MS) {
                    ESP_LOGI(TAG, "%s long-press", BTN[b].name);
                    sleep_now();
                }
            } else {
                held_ms[b] = 0;
                armed[b] = true;
            }
        }

#if CONFIG_COMMANDER_AUTO_SLEEP_MIN > 0
        uint32_t idle_ms = 0;
        if (lvgl_port_lock(POLL_MS)) {
            idle_ms = lv_display_get_inactive_time(display_get());
            lvgl_port_unlock();
        }
        /* Stick and buttons count as activity too, not just touches. */
        const uint32_t since = (uint32_t)(esp_timer_get_time() / 1000) - s_activity_ms;
        if (since < idle_ms) {
            idle_ms = since;
        }
        if (idle_ms >= CONFIG_COMMANDER_AUTO_SLEEP_MIN * 60000u && !audio_is_playing()) {
            ESP_LOGI(TAG, "idle for %d min", CONFIG_COMMANDER_AUTO_SLEEP_MIN);
            sleep_now();
        }
#endif
    }
}

void power_init(void)
{
    xTaskCreate(power_task, "power", 3072, NULL, 3, &s_task);
}

void power_note_activity(void)
{
    s_activity_ms = (uint32_t)(esp_timer_get_time() / 1000);
}

void power_get_sleep_report(power_sleep_report_t *r)
{
    *r = s_report;
}

void power_request_sleep(void)
{
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}
