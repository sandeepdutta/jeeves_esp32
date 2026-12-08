#pragma once

#include <stdbool.h>

/*
 * Deep sleep. Everything the firmware controls is switched off (Wi-Fi,
 * amp, backlight, LCD controller, LEDs); the chip draws ~10 uA. Wakes on
 * the BOOT button, which restarts the firmware.
 *
 * Triggers: long-press BOOT (1.5 s), power_request_sleep() (Info tab
 * button), or no touch for CONFIG_COMMANDER_AUTO_SLEEP_MIN minutes.
 */

/* Call first in app_main: releases pin holds left from the last sleep. */
void power_early_init(void);

/* Start the BOOT long-press / inactivity watcher. Call after the UI is up. */
void power_init(void);

/* True if this boot is a wake from deep sleep (not a reset/power-on). */
bool power_woke_from_sleep(void);

/* Ask the watcher task to go to sleep. Safe from LVGL callbacks. */
void power_request_sleep(void);
