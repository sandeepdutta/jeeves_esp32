#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * The robot's saved locations, for the Locations page. Agreed with the
 * robot side (jeeves_gui web_server), all std_msgs/String:
 *   /jeeves_gui/locations  robot -> us: names joined by "\n", web GUI order,
 *                          sent on change and every 2 s
 *   /jeeves_gui/status     robot -> us: the web GUI status line ("Going to
 *                          desk left", "Task succeeded", ...), same timing
 *   /jeeves_gui/command    us -> robot: "go <name>" (a GUI location button),
 *                          "cancel" (the GUI Cancel button) or "snapshot"
 *                          (the GUI Save Snapshot button: the rosbag
 *                          recorder writes its last ~6 min of all topics)
 *   /jeeves_gui/snapshot   robot -> us, latched: "Snapshot saving", then
 *                          "Snapshot saved HH:MM:SS" or
 *                          "Snapshot failed: <reason>"
 * Thread-safe.
 */

#define ROBOT_LOC_MAX     24    /* names kept; the page shows 6 at a time */
#define ROBOT_LOC_NAME    24    /* incl. NUL */
#define ROBOT_LOC_STATUS  96    /* incl. NUL */
#define ROBOT_LOC_CMD     (ROBOT_LOC_NAME + 4)
#define ROBOT_LOC_SNAP    64    /* incl. NUL */

typedef struct {
    int n;                                  /* names shown (<= ROBOT_LOC_MAX) */
    int total;                              /* names the robot sent */
    char name[ROBOT_LOC_MAX][ROBOT_LOC_NAME];
    char status[ROBOT_LOC_STATUS];          /* "" = none received */
    uint32_t version;                       /* bumps when the names change */
    char snapshot[ROBOT_LOC_SNAP];          /* last snapshot line, "" = none */
    bool snap_waiting;                      /* we asked, no result yet */
    uint32_t snap_asked_ms;                 /* when we asked (esp_log_timestamp) */
} robot_locations_t;

/* From ros_link. */
void robot_locations_set_list(const char *text, int len);   /* "\n"-separated */
void robot_locations_set_status(const char *text, int len);
void robot_locations_set_snapshot(const char *text, int len);
void robot_locations_clear(void);                           /* link lost */
void robot_locations_get(robot_locations_t *out);
/* Robot state from the GUI status line. NOT_READY until the robot has
 * said anything, and while it says "Nav not ready" (nav2 stack not active
 * yet); BUSY while a task runs ("Going to", "Follow me: ", ...). */
typedef enum { ROBOT_NOT_READY, ROBOT_IDLE, ROBOT_BUSY } robot_state_t;
robot_state_t robot_locations_task_state(void);

/* From the UI. */
void robot_locations_go(int i);
void robot_locations_cancel(void);
void robot_locations_snapshot(void);
/* From ros_link: the pending command ("go <name>" / "cancel" / "snapshot"). */
bool robot_locations_take_command(char *cmd, int len);
