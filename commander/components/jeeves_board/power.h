#pragma once

#include <stdbool.h>

/*
 * Deep sleep. Everything the firmware controls is switched off (Wi-Fi,
 * amp, backlight, LCD controller, LEDs). Waking restarts the firmware.
 *
 * Wakes on BOOT or button 1 (IO25).
 *
 * Triggers: long-press BOOT or button 1 (1.5 s), power_request_sleep()
 * (Info tab button), or no touch for CONFIG_COMMANDER_AUTO_SLEEP_MIN minutes.
 */

/* Call first in app_main: releases pin holds left from the last sleep. */
void power_early_init(void);

/* Start the BOOT long-press / inactivity watcher. Call after the UI is up. */
void power_init(void);

/* True if this boot is a wake from deep sleep (not a reset/power-on). */
bool power_woke_from_sleep(void);

/* The user did something other than touch the screen (stick, buttons):
 * restarts the auto-sleep countdown. Cheap; call as often as you like. */
void power_note_activity(void);

/* Ask the watcher task to go to sleep. Safe from LVGL callbacks. */
void power_request_sleep(void);

/*
 * Battery watch during deep sleep: every CONFIG_COMMANDER_SLEEP_BATTERY_CHECK_MIN
 * the chip wakes on a timer, reads the battery inside power_early_init()
 * (pins still held: screen, amp and radio stay off) and sleeps again.
 * Below CONFIG_COMMANDER_BATTERY_LOW_MV it stops checking and waits for a
 * button. The summary is available after the next button wake.
 */
typedef struct {
    bool valid;            /* this boot is a wake with sleep battery data */
    bool low;              /* checks stopped: battery fell below the limit */
    int start_mv;          /* battery when going to sleep */
    int last_mv;           /* last check while asleep (0 = no check ran) */
    int min_mv;            /* lowest check while asleep */
    unsigned checks;       /* timer checks done */
    unsigned asleep_min;   /* approx. time asleep (checks x interval) */
} power_sleep_report_t;

void power_get_sleep_report(power_sleep_report_t *r);
