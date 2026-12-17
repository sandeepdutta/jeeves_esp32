#pragma once

#include <stdbool.h>

/*
 * Common start-up for every Jeeves Commander app: power/sleep state, NVS,
 * LEDs and BOOT, battery, speaker, mic, joystick, buttons, display + touch
 * (calibration screen if needed or BOOT held at reset), optional Wi-Fi,
 * backlight, start-up chirp, sleep handling and the battery log.
 */
typedef struct {
    const char *name;          /* for the log */
    void (*early)(void);       /* after buttons are up, before the display */
    void (*build_ui)(void);    /* called with the LVGL lock held */
} jeeves_start_cfg_t;

void jeeves_start(const jeeves_start_cfg_t *cfg);
