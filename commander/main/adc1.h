#pragma once

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

/*
 * Shared ADC1 (oneshot, 12 dB attenuation, line-fitting calibration).
 * Battery (IO34) and joystick (IO35, IO39) all live on ADC1; ADC2 is
 * unusable while Wi-Fi runs. Reads are serialised with a mutex.
 */

esp_err_t adc1_init(void);

/* Add a channel. Idempotent per channel. */
esp_err_t adc1_add_channel(adc_channel_t ch);

/* Average of n raw reads (0-4095), or -1 on error. */
int adc1_read_raw(adc_channel_t ch, int n);

/* Average of n reads converted to mV at the pin, or -1 on error. */
int adc1_read_mv(adc_channel_t ch, int n);
