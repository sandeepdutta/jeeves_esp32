#pragma once

#include "lvgl.h"

/*
 * Battery icon + percentage, green / yellow / red, on LVGL's top layer at the
 * top right of every screen. Updated every 5 s, smoothed, with hysteresis on
 * the colour bands. Reserve BATTERY_INDICATOR_W px at the right of any bar
 * it sits over. Call with the LVGL lock held.
 */

#define BATTERY_INDICATOR_W  76

void battery_indicator_create(int height);

/* Single-cell LiPo resting voltage (mV) -> charge 0..100 %. */
int battery_lipo_percent(int mv);

/* Last smoothed battery percentage, or -1 before the first reading. */
int battery_indicator_percent(void);
