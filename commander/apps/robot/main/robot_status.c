#include "robot_status.h"

#include "freertos/FreeRTOS.h"

/* jeeves_msgs/LedSetMsg commands we act on */
#define LED_SINGLE  0
#define LED_FB      1     /* what jeeves_diagnostics sends */
#define LED_SET_ALL 5

/* Web GUI order; index = LedSetMsg led_number. */
static const char *const NAMES[ROBOT_STATUS_N] = {
    "Camera Back", "Camera Front", "Localization", "Wheels",
    "ToF Sensors", "Battery", "YOLO", "Navigation",
};

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static robot_status_t s_st;

const char *robot_status_name(int i)
{
    return i >= 0 && i < ROBOT_STATUS_N ? NAMES[i] : "?";
}

/* The robot uses dim values: green (0,5,0), yellow (5,5,0), red (5,0,0). */
static robot_status_level_t level_of(int32_t r, int32_t g)
{
    if (r > 0 && g > 0) {
        return ROBOT_STATUS_WARN;
    }
    if (g > 0) {
        return ROBOT_STATUS_OK;
    }
    if (r > 0) {
        return ROBOT_STATUS_ERROR;
    }
    return ROBOT_STATUS_OFF;
}

void robot_status_led(uint8_t cmd, int32_t number, int32_t r, int32_t g, int32_t b)
{
    (void)b;
    const robot_status_level_t l = level_of(r, g);
    portENTER_CRITICAL(&s_lock);
    if (cmd == LED_SET_ALL) {
        for (int i = 0; i < ROBOT_STATUS_N; i++) {
            s_st.level[i] = l;
        }
    } else if ((cmd == LED_FB || cmd == LED_SINGLE) && number >= 0 && number < ROBOT_STATUS_N) {
        s_st.level[number] = l;
    }
    s_st.updates++;
    portEXIT_CRITICAL(&s_lock);
}

void robot_status_reset(void)
{
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < ROBOT_STATUS_N; i++) {
        s_st.level[i] = ROBOT_STATUS_UNKNOWN;
    }
    portEXIT_CRITICAL(&s_lock);
}

void robot_status_get(robot_status_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_st;
    portEXIT_CRITICAL(&s_lock);
}
