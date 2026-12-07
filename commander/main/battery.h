#pragma once

#include "esp_err.h"

/* Battery sense on IO34 (ADC1_CH6). The wiki does not document the divider;
 * BATTERY_DIVIDER is the assumed ratio (pin voltage -> battery voltage). */
#define BATTERY_DIVIDER 2

esp_err_t battery_init(void);

/* Calibrated voltage at the ADC pin in mV, or -1 on error. */
int battery_pin_mv(void);
