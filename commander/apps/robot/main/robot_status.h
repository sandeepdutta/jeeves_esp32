#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * The robot's 8 status lights, the same ones as its web GUI, for the Status
 * page. The robot's jeeves_diagnostics node publishes them on
 * /jeeves_diagnostics/led_set (jeeves_msgs/LedSetMsg), one message per light
 * when its colour changes, and all 8 again when a new subscriber appears.
 * There is no heartbeat: a steady robot sends nothing, so the lights only
 * turn grey (unknown) when the micro-ROS link is lost. Thread-safe.
 */

#define ROBOT_STATUS_N 8

typedef enum {
    ROBOT_STATUS_UNKNOWN = 0,  /* grey: no data since the link came up */
    ROBOT_STATUS_OFF,          /* robot sent 0,0,0 (it has no data yet) */
    ROBOT_STATUS_OK,           /* green */
    ROBOT_STATUS_WARN,         /* yellow */
    ROBOT_STATUS_ERROR,        /* red */
} robot_status_level_t;

typedef struct {
    robot_status_level_t level[ROBOT_STATUS_N];
    uint32_t updates;          /* messages taken since boot */
} robot_status_t;

/* Label of light i, in web GUI order (left to right). */
const char *robot_status_name(int i);

/* One LedSetMsg: led_cmd, led_number and colour (each 0..255). */
void robot_status_led(uint8_t cmd, int32_t number, int32_t r, int32_t g, int32_t b);
/* All lights back to unknown (the link went down or came back). */
void robot_status_reset(void);
void robot_status_get(robot_status_t *out);
