#pragma once

#include <stdbool.h>
#include "esp_err.h"

/*
 * Two applications share the flash (see partitions.csv):
 *   ota_0  APP_ROBOT    robot control app, boots by default
 *   ota_1  APP_BRINGUP  test & bring-up app
 * Slots are found by the project name in each image, not by position.
 *
 * The bring-up app is a one-session visit: it points the next boot back at
 * the robot app as soon as it starts, so a reset or power cycle returns to
 * the robot app. Deep sleep is the exception: power.c calls
 * appswitch_keep_across_sleep() so a wake comes back to the same app.
 */

#define APP_ROBOT    "jeeves_robot"
#define APP_BRINGUP  "jeeves_bringup"

/* True if an image of that project is in one of the app slots. */
bool appswitch_available(const char *project);

/* Boot the named app now (does not return on success). */
esp_err_t appswitch_to(const char *project);

/* Make the next normal boot run the named app, without restarting. */
esp_err_t appswitch_set_next(const char *project);

/* Point the next boot at the running app (called just before deep sleep). */
void appswitch_keep_across_sleep(void);

/* Project name of the running app. */
const char *appswitch_running(void);

/* Log both slots: which app is in each and which boots next. */
void appswitch_log_slots(void);
