/*
 * Jeeves Commander test & bring-up app: one tab per peripheral (screen,
 * touch, sound, mic, joystick, buttons, info). Used when a new Commander is
 * built or tested; the robot control app is what normally runs.
 */
#include "appswitch.h"
#include "jeeves_board.h"
#include "ui.h"

static void early(void)
{
    /* One-session visit: the next reset or power cycle goes back to the
     * robot app. Deep sleep keeps us here (power.c re-selects this app). */
    if (appswitch_available(APP_ROBOT)) {
        appswitch_set_next(APP_ROBOT);
    }
}

void app_main(void)
{
    static const jeeves_start_cfg_t cfg = {
        .name = "bring-up app",
        .early = early,
        .build_ui = ui_create,
    };
    jeeves_start(&cfg);
}
