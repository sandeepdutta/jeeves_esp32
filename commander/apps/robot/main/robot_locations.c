#include "robot_locations.h"

#include <string.h>
#include "audio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "locations";

/* Task result tones, from the robot's GUI status line (strings agreed with
 * the robot side). A tone plays only when the line changes from a running
 * state to a result, so a result seen at connect or in the 2 s resend never
 * beeps. The robot always publishes the running text before the result,
 * even for a task too short for its 0.5 s status timer.
 *   running : "Going to <name>", "Follow me: <state>", "Task in progress"
 *             (voice move/turn, tele-op)
 *   results : "Task succeeded" -> success, "Task aborted" (incl. Nav2
 *             failure/timeout) -> failure, "Follow me ended: <reason>" ->
 *             neutral, "Task cancelled" -> none (the user asked for it)
 *   idle    : "Task idle"
 *   not up : "Nav not ready" (nav2 stack not active yet) */
#define NAV_NOT_READY "Nav not ready"
/* The robot resends its status every 2 s. Silence longer than this means
 * its GUI node is gone (it stops with nav2), so count it as not ready. */
#define STATUS_STALE_MS 5000
static uint32_t s_status_ms;                /* when the last status arrived */
typedef enum { RESULT_NONE, RESULT_SUCCEEDED, RESULT_ABORTED, RESULT_CANCELLED, RESULT_ENDED } result_t;

static bool starts_with(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

static bool is_running(const char *st)
{
    return starts_with(st, "Going to ") || starts_with(st, "Follow me: ") ||
           strcmp(st, "Task in progress") == 0;
}

static result_t result_of(const char *st)
{
    if (strcmp(st, "Task succeeded") == 0) {
        return RESULT_SUCCEEDED;
    }
    if (strcmp(st, "Task aborted") == 0) {
        return RESULT_ABORTED;
    }
    if (strcmp(st, "Task cancelled") == 0) {
        return RESULT_CANCELLED;
    }
    if (starts_with(st, "Follow me ended")) {
        return RESULT_ENDED;
    }
    return RESULT_NONE;
}

static void play_result(result_t r)
{
    switch (r) {
    case RESULT_SUCCEEDED: audio_play_cue(AUDIO_CUE_SUCCESS); break;
    case RESULT_ABORTED:   audio_play_cue(AUDIO_CUE_FAILURE); break;
    case RESULT_ENDED:     audio_play_cue(AUDIO_CUE_NEUTRAL); break;
    default:               break;      /* cancelled: the user asked for it, no tone */
    }
}

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static robot_locations_t s_loc;
static char s_cmd[ROBOT_LOC_CMD];           /* "" = nothing pending */

void robot_locations_set_list(const char *text, int len)
{
    robot_locations_t tmp = { 0 };
    int start = 0;
    for (int i = 0; i <= len; i++) {
        if (i < len && text[i] != '\n') {
            continue;
        }
        int n = i - start;
        if (n > 0 && text[start + n - 1] == '\r') {
            n--;
        }
        if (n > 0) {
            if (tmp.n < ROBOT_LOC_MAX) {
                if (n >= ROBOT_LOC_NAME) {
                    n = ROBOT_LOC_NAME - 1;
                }
                memcpy(tmp.name[tmp.n], text + start, (size_t)n);
                tmp.name[tmp.n][n] = '\0';
                tmp.n++;
            }
            tmp.total++;
        }
        start = i + 1;
    }
    portENTER_CRITICAL(&s_lock);
    const bool changed = tmp.n != s_loc.n || tmp.total != s_loc.total ||
                         memcmp(tmp.name, s_loc.name, sizeof(tmp.name)) != 0;
    if (changed) {
        memcpy(s_loc.name, tmp.name, sizeof(tmp.name));
        s_loc.n = tmp.n;
        s_loc.total = tmp.total;
        s_loc.version++;
    }
    portEXIT_CRITICAL(&s_lock);
}

void robot_locations_set_status(const char *text, int len)
{
    if (len >= ROBOT_LOC_STATUS) {
        len = ROBOT_LOC_STATUS - 1;
    }
    char now[ROBOT_LOC_STATUS], before[ROBOT_LOC_STATUS];
    memcpy(now, text, (size_t)len);
    now[len] = '\0';
    portENTER_CRITICAL(&s_lock);
    memcpy(before, s_loc.status, sizeof(before));
    memcpy(s_loc.status, now, sizeof(now));
    s_status_ms = esp_log_timestamp();
    portEXIT_CRITICAL(&s_lock);

    if (strcmp(before, now) == 0) {
        return;                                 /* the 2 s resend */
    }
    ESP_LOGI(TAG, "robot status: \"%s\"", now);
    const result_t r = result_of(now);
    if (r != RESULT_NONE && is_running(before)) {
        ESP_LOGI(TAG, "task result: \"%s\" (was \"%s\")", now, before);
        play_result(r);
    }
}

/* Snapshot result. A tone plays only for a result to our own request, so
 * the latched last result seen at connect, or a snapshot taken from the
 * web GUI, stays quiet. */
void robot_locations_set_snapshot(const char *text, int len)
{
    if (len >= ROBOT_LOC_SNAP) {
        len = ROBOT_LOC_SNAP - 1;
    }
    char now[ROBOT_LOC_SNAP];
    memcpy(now, text, (size_t)len);
    now[len] = '\0';
    const bool saved = starts_with(now, "Snapshot saved");
    const bool failed = starts_with(now, "Snapshot failed");
    bool changed, ours = false;
    portENTER_CRITICAL(&s_lock);
    changed = strcmp(s_loc.snapshot, now) != 0;
    memcpy(s_loc.snapshot, now, sizeof(now));
    if (changed && (saved || failed)) {
        ours = s_loc.snap_waiting;
        s_loc.snap_waiting = false;
    }
    portEXIT_CRITICAL(&s_lock);
    if (!changed) {
        return;
    }
    ESP_LOGI(TAG, "snapshot: \"%s\"%s", now, ours ? " (ours)" : "");
    if (ours) {
        audio_play_cue(saved ? AUDIO_CUE_SUCCESS : AUDIO_CUE_FAILURE);
    }
}

void robot_locations_snapshot(void)
{
    portENTER_CRITICAL(&s_lock);
    strlcpy(s_cmd, "snapshot", sizeof(s_cmd));
    s_loc.snap_waiting = true;
    s_loc.snap_asked_ms = esp_log_timestamp();
    portEXIT_CRITICAL(&s_lock);
}

void robot_locations_clear(void)
{
    portENTER_CRITICAL(&s_lock);
    s_loc.status[0] = '\0';
    s_loc.snapshot[0] = '\0';
    s_loc.snap_waiting = false;
    s_cmd[0] = '\0';                /* a press while disconnected is dropped */
    portEXIT_CRITICAL(&s_lock);
}

void robot_locations_get(robot_locations_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_loc;
    portEXIT_CRITICAL(&s_lock);
}

robot_state_t robot_locations_task_state(void)
{
    portENTER_CRITICAL(&s_lock);
    const bool stale = esp_log_timestamp() - s_status_ms > STATUS_STALE_MS;
    const robot_state_t st = stale || s_loc.status[0] == '\0' || strcmp(s_loc.status, NAV_NOT_READY) == 0 ? ROBOT_NOT_READY
                           : is_running(s_loc.status) ? ROBOT_BUSY : ROBOT_IDLE;
    portEXIT_CRITICAL(&s_lock);
    return st;
}

void robot_locations_go(int i)
{
    portENTER_CRITICAL(&s_lock);
    if (i >= 0 && i < s_loc.n) {
        strlcpy(s_cmd, "go ", sizeof(s_cmd));
        strlcat(s_cmd, s_loc.name[i], sizeof(s_cmd));
    }
    portEXIT_CRITICAL(&s_lock);
}

void robot_locations_cancel(void)
{
    portENTER_CRITICAL(&s_lock);
    strlcpy(s_cmd, "cancel", sizeof(s_cmd));
    portEXIT_CRITICAL(&s_lock);
}

bool robot_locations_take_command(char *cmd, int len)
{
    portENTER_CRITICAL(&s_lock);
    const bool any = s_cmd[0] != '\0';
    if (any) {
        strlcpy(cmd, s_cmd, (size_t)len);
        s_cmd[0] = '\0';
    }
    portEXIT_CRITICAL(&s_lock);
    return any;
}
