#include "buttons.h"

#include <inttypes.h>

#include "board.h"
#include "power.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "buttons";

#define POLL_MS         10
#define DEBOUNCE_POLLS  3

static const int PINS[BUTTON_COUNT] = { BOARD_BTN1, BOARD_BTN2 };
static button_state_t s_st[BUTTON_COUNT];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static void buttons_task(void *arg)
{
    (void)arg;
    int count[BUTTON_COUNT] = { 0 };
    bool last_raw[BUTTON_COUNT] = { false };
    while (true) {
        for (int b = 0; b < BUTTON_COUNT; b++) {
            const bool raw = gpio_get_level(PINS[b]) == 0;
            portENTER_CRITICAL(&s_lock);
            button_state_t *s = &s_st[b];
            s->raw_low = raw;
            if (raw != last_raw[b] && raw != s->pressed) {
                s->bounces++;              /* corrected below if it holds */
            }
            last_raw[b] = raw;
            bool changed = false;
            if (raw != s->pressed) {
                if (++count[b] >= DEBOUNCE_POLLS) {
                    count[b] = 0;
                    s->pressed = raw;
                    s->bounces--;          /* this edge was real */
                    if (raw) {
                        s->presses++;
                        power_note_activity();
                    }
                    changed = true;
                }
            } else {
                count[b] = 0;
            }
            const button_state_t snap = *s;
            portEXIT_CRITICAL(&s_lock);
            if (changed) {
                ESP_LOGI(TAG, "button %d (IO%d) %s, presses %" PRIu32 ", bounces %" PRIu32,
                         b + 1, PINS[b], snap.pressed ? "PRESSED" : "released",
                         snap.presses, snap.bounces);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

esp_err_t buttons_init(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << BOARD_BTN1) | (1ULL << BOARD_BTN2),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&cfg), TAG, "gpio");
    for (int b = 0; b < BUTTON_COUNT; b++) {
        s_st[b].gpio = PINS[b];
    }
    BaseType_t ok = xTaskCreate(buttons_task, "buttons", 3072, NULL, 4, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    vTaskDelay(pdMS_TO_TICKS(5));
    ESP_LOGI(TAG, "button 1 IO%d (%s), button 2 IO%d (%s) at boot",
             BOARD_BTN1, gpio_get_level(BOARD_BTN1) ? "high" : "LOW",
             BOARD_BTN2, gpio_get_level(BOARD_BTN2) ? "high" : "LOW");
    return ESP_OK;
}

void buttons_get(int idx, button_state_t *st)
{
    portENTER_CRITICAL(&s_lock);
    *st = s_st[idx];
    portEXIT_CRITICAL(&s_lock);
}
