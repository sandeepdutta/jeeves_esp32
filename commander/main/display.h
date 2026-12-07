#pragma once

#include "esp_err.h"
#include "lvgl.h"

/* Bring up SPI bus, ST7796 panel, XPT2046 touch, backlight and LVGL. */
esp_err_t display_init(void);

/* Backlight brightness, 0-100 %. */
void display_set_brightness(int percent);
int display_get_brightness(void);

lv_display_t *display_get(void);
lv_indev_t *display_get_touch(void);
