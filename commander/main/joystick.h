#pragma once

#include <stdbool.h>
#include "esp_err.h"

/*
 * Analog thumb joystick (potentiometers on 3.3 V): VRx IO35, VRy IO39
 * (ADC1), push switch SW IO32 to GND (internal pull-up).
 *
 * The centre is captured at init, so leave the stick alone at boot.
 * The range per side starts at a guess and widens as the stick is moved
 * to its limits, so push it to each edge once to calibrate.
 */

typedef enum {
    JOY_CENTER, JOY_UP, JOY_UP_RIGHT, JOY_RIGHT, JOY_DOWN_RIGHT,
    JOY_DOWN, JOY_DOWN_LEFT, JOY_LEFT, JOY_UP_LEFT,
} joy_dir_t;

typedef struct {
    int raw_x, raw_y;      /* 0-4095 */
    int center_x, center_y;
    int x, y;              /* -100..100 after dead zone, +x right, +y up */
    bool pressed;
    joy_dir_t dir;
} joy_state_t;

esp_err_t joystick_init(void);
void joystick_get(joy_state_t *st);
const char *joystick_dir_name(joy_dir_t d);

/* Re-capture the centre (stick must be at rest). */
void joystick_recenter(void);
