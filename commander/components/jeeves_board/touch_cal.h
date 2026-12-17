#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "lvgl.h"

/*
 * Resistive touch calibration.
 *
 * The XPT2046 delivers raw 12-bit ADC values whose orientation, offset and
 * scale depend on the panel. A 3-point affine fit maps raw -> native screen
 * pixels (portrait 320x480, before LVGL rotation), handling swap/mirror and
 * any small skew. The result is kept in NVS.
 */

typedef void (*touch_cal_done_cb_t)(void);

/* Load calibration from NVS. Returns true if a valid one was found. */
bool touch_cal_load(void);
bool touch_cal_is_valid(void);

/* Map raw ADC values to native screen coordinates (clamped). */
void touch_cal_apply(uint16_t raw_x, uint16_t raw_y, uint16_t *x, uint16_t *y);

/* Fed by the touch driver hook with every pressed sample. */
void touch_cal_record_raw(uint16_t raw_x, uint16_t raw_y, uint16_t z);

/* Last raw sample; returns true if the panel is currently pressed. */
bool touch_cal_get_raw(uint16_t *raw_x, uint16_t *raw_y, uint16_t *z);

/* Coefficients for display: x = k[0]*rx + k[1]*ry + k[2], y = k[3]*rx + k[4]*ry + k[5] */
void touch_cal_get_coeffs(float k[6]);

/* Show the interactive calibration screen. Must be called with the LVGL lock
 * held. done_cb (optional) runs in the LVGL task once calibration is saved. */
void touch_cal_start(touch_cal_done_cb_t done_cb);
