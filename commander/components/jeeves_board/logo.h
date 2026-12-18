#pragma once

#include "lvgl.h"

/*
 * The Jeeves "HR" logo, drawn with LVGL shapes (no bitmap): a light grey
 * rounded tile with a navy outline, a black H and R sharing the middle
 * stem, and two red blocks at the foot of the stems.
 * Native size LOGO_W x LOGO_H; scale 0.5 = half size. LVGL lock held.
 */

#define LOGO_W 242
#define LOGO_H 268

lv_obj_t *logo_create(lv_obj_t *parent, float scale);
