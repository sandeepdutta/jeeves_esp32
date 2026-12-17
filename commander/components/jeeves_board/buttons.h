#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/*
 * Two push buttons to GND with internal pull-ups:
 *   button 1 IO25 (RTC pin, could wake from deep sleep)
 *   button 2 IO21
 * Polled every 10 ms; a level must hold 3 polls (30 ms) to count.
 */

#define BUTTON_COUNT 2

typedef struct {
    int gpio;
    bool pressed;          /* debounced */
    bool raw_low;          /* instantaneous pin level is LOW */
    uint32_t presses;      /* debounced press count since boot */
    uint32_t bounces;      /* raw edges that did not survive debounce */
} button_state_t;

esp_err_t buttons_init(void);
void buttons_get(int idx, button_state_t *st);
