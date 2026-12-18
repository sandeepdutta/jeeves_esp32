#pragma once

#include "lvgl.h"

/*
 * Wi-Fi signal icon drawn with LVGL arcs: a dot and three arcs, lit by
 * signal strength (RSSI, with hysteresis so it doesn't flicker):
 *
 *   >= -60 dBm  3 arcs  white      excellent
 *   >= -70 dBm  2 arcs  white      good
 *   >= -80 dBm  1 arc   yellow     fair
 *   <  -80 dBm  dot     red        weak
 *   not connected       all grey
 *
 * Call with the LVGL lock held.
 */

#define WIFI_ICON_W  28
#define WIFI_ICON_H  20

lv_obj_t *wifi_icon_create(lv_obj_t *parent);

/* connected = false greys it out; rssi in dBm is used when connected. */
void wifi_icon_set(lv_obj_t *icon, bool connected, int rssi);
