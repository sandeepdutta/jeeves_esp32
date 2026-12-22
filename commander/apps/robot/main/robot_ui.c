/*
 * Robot control screen (480x320 landscape):
 *   top bar   : title, micro-ROS link, Wi-Fi signal + IP, battery (top right)
 *   left      : cmd_vel being commanded
 *   right     : voice status, hold-to-switch to the test app
 *   bottom    : Home / Locations / Status buttons
 * Locations and Status swap the body for the robot's saved locations or
 * its status lights (the same ones as its web GUI); Home brings the
 * control body back.
 */
#include "robot_ui.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include "robot_locations.h"
#include "audio.h"
#include "robot_status.h"
#include "esp_log.h"
#include "appswitch.h"
#include "battery_indicator.h"
#include "buttons.h"
#include "joystick.h"
#include "lvgl.h"
#include "robot_image.h"
#include "ros_link.h"
#include "teleop.h"
#include "mic.h"
#include "voice.h"
#include "wifi.h"
#include "wifi_icon.h"

#define BAR_H    34
#define NAV_H    56             /* bottom button row */

static lv_obj_t *s_wifi_icon;
static lv_obj_t *s_img;      /* camera picture on Home */
static lv_obj_t *s_busy;     /* "Wait" / "Idle" / "Busy" pill, left of the ROS link */
static lv_obj_t *s_lin, *s_ang, *s_link, *s_wifi, *s_voice, *s_level;

/* Pages that share the space between the top bar and the buttons. */
static lv_obj_t *s_home, *s_status, *s_locs;
enum { NAV_HOME, NAV_LOCATIONS, NAV_STATUS };
static int s_page = NAV_HOME;

/* Locations page: LOC_PER_PAGE buttons (2 columns x 2 rows) with
 * previous / next and a "page 1 of 2" line when there are more. */
#define LOC_PER_PAGE 4
static lv_obj_t *s_loc_note, *s_loc_cancel, *s_loc_btn[LOC_PER_PAGE], *s_loc_lbl[LOC_PER_PAGE];
static lv_obj_t *s_loc_prev, *s_loc_next, *s_loc_pages;
static uint32_t s_loc_version = UINT32_MAX;
static int s_loc_page, s_loc_shown_page = -1;

static lv_obj_t *label(lv_obj_t *parent, const char *text);

/* The pages refresh every 50 ms. Only touch a widget when its value really
 * changes: setting a colour or text always redraws it, and steady redraws
 * keep the 40 MHz display bus busy. Its harmonics (60 x 40 MHz = 2.4 GHz)
 * then sit right on Wi-Fi, next to the antenna, and the link drops. */
static void set_text(lv_obj_t *l, const char *text)
{
    if (strcmp(lv_label_get_text(l), text) != 0) {
        lv_label_set_text(l, text);
    }
}

static void set_bg(lv_obj_t *o, lv_color_t c)
{
    if (!lv_color_eq(lv_obj_get_style_bg_color(o, LV_PART_MAIN), c)) {
        lv_obj_set_style_bg_color(o, c, 0);
    }
}

static void set_text_color(lv_obj_t *o, lv_color_t c)
{
    if (!lv_color_eq(lv_obj_get_style_text_color(o, LV_PART_MAIN), c)) {
        lv_obj_set_style_text_color(o, c, 0);
    }
}

/* Status page: a big dot + label per light, 2 columns x 4 rows, same
 * order and colours as the robot's web GUI. */
static lv_obj_t *s_st_note, *s_st_dot[ROBOT_STATUS_N];

static lv_color_t level_color(robot_status_level_t l)
{
    switch (l) {
    case ROBOT_STATUS_OK:    return lv_palette_main(LV_PALETTE_GREEN);
    case ROBOT_STATUS_WARN:  return lv_palette_main(LV_PALETTE_YELLOW);
    case ROBOT_STATUS_ERROR: return lv_palette_main(LV_PALETTE_RED);
    case ROBOT_STATUS_OFF:   return lv_palette_darken(LV_PALETTE_GREY, 3);
    default:                 return lv_palette_main(LV_PALETTE_GREY);
    }
}

static void status_update(void)
{
    robot_status_t st;
    robot_status_get(&st);
    const bool up = ros_link_state() == ROS_LINK_CONNECTED;
    bool any = false;
    for (int i = 0; i < ROBOT_STATUS_N; i++) {
        const robot_status_level_t l = up ? st.level[i] : ROBOT_STATUS_UNKNOWN;
        any |= l != ROBOT_STATUS_UNKNOWN;
        set_bg(s_st_dot[i], level_color(l));
    }
    if (!up) {
        set_text(s_st_note, "robot not connected");
    } else if (!any) {
        set_text(s_st_note, "waiting for the robot");
    } else {
        set_text(s_st_note, "");
    }
}

/* The robot's status line says "Going to <name>" while a location task
 * runs (names are lower-case on both sides). */
static bool going_to(const char *status, const char *name)
{
    static const char PREFIX[] = "Going to ";
    return strncmp(status, PREFIX, sizeof(PREFIX) - 1) == 0 &&
           strcasecmp(status + sizeof(PREFIX) - 1, name) == 0;
}

static bool task_running(const char *status)
{
    return strncmp(status, "Going to ", 9) == 0 || strcmp(status, "Task in progress") == 0 ||
           strncmp(status, "Follow me: ", 11) == 0;     /* not "Follow me ended" */
}

/* ~800 bytes, so off the LVGL task stack; shared by the Locations page and
 * the Home page snapshot line (both run on the LVGL task only). */
static robot_locations_t s_loc_buf;

static void locations_update(void)
{
    robot_locations_t *const loc = &s_loc_buf;
    robot_locations_get(loc);
    const int pages = loc->n > 0 ? (loc->n + LOC_PER_PAGE - 1) / LOC_PER_PAGE : 1;
    if (s_loc_page >= pages) {
        s_loc_page = pages - 1;
    }
    const int first = s_loc_page * LOC_PER_PAGE;
    if (loc->version != s_loc_version || s_loc_page != s_loc_shown_page) {   /* relabel */
        s_loc_version = loc->version;
        s_loc_shown_page = s_loc_page;
        for (int k = 0; k < LOC_PER_PAGE; k++) {
            const int i = first + k;
            lv_obj_set_hidden(s_loc_btn[k], i >= loc->n);
            if (i < loc->n) {
                set_text(s_loc_lbl[k], loc->name[i]);
            }
        }
        /* More than one page: show where we are and that there is more. */
        lv_obj_set_hidden(s_loc_prev, pages < 2);
        lv_obj_set_hidden(s_loc_next, pages < 2);
        lv_obj_set_state(s_loc_prev, LV_STATE_DISABLED, s_loc_page == 0);
        lv_obj_set_state(s_loc_next, LV_STATE_DISABLED, s_loc_page >= pages - 1);
        char buf[48];
        if (pages > 1) {
            snprintf(buf, sizeof(buf), "Page %d of %d  -  %d places", s_loc_page + 1, pages, loc->n);
        } else {
            snprintf(buf, sizeof(buf), loc->n == 1 ? "%d place" : "%d places", loc->n);
        }
        set_text(s_loc_pages, loc->n > 0 ? buf : "");
    }
    const bool up = ros_link_state() == ROS_LINK_CONNECTED;
    /* Places stay grey until the robot's nav2 stack is ready. */
    const bool ready = up && robot_locations_task_state() != ROBOT_NOT_READY;
    for (int k = 0; k < LOC_PER_PAGE && first + k < loc->n; k++) {
        lv_obj_set_state(s_loc_btn[k], LV_STATE_DISABLED, !ready);
        lv_obj_set_state(s_loc_btn[k], LV_STATE_CHECKED, up && going_to(loc->status, loc->name[first + k]));
    }
    /* Cancel: green while a task runs, red when idle, like the web GUI. */
    const bool running = up && task_running(loc->status);
    lv_obj_set_state(s_loc_cancel, LV_STATE_DISABLED, !up);
    set_bg(s_loc_cancel, lv_palette_main(running ? LV_PALETTE_GREEN : LV_PALETTE_RED));

    if (!up) {
        set_text(s_loc_note, "robot not connected");
    } else if (!ready && loc->n > 0) {
        set_text(s_loc_note, "navigation not ready");
    } else if (loc->n == 0) {
        set_text(s_loc_note, "waiting for the robot");
    } else if (loc->status[0]) {
        set_text(s_loc_note, loc->status);
    } else {
        set_text(s_loc_note, "");
    }
}

/* Quiet chirp on every on-screen button press (enabled buttons only: a
 * disabled button sends no CLICKED event). */
static void tweet(void)
{
    audio_play_cue(AUDIO_CUE_TWEET);
}

/* A location press drives the robot, so only a clean tap counts: a press
 * that slid more than LOC_TAP_SLOP px (a swipe, or a finger aimed at the
 * page arrows) is ignored. */
#define LOC_TAP_SLOP 16
static lv_point_t s_loc_down;

static void loc_down_cb(lv_event_t *e)
{
    (void)e;
    lv_indev_get_point(lv_indev_active(), &s_loc_down);
}

static void loc_cb(lv_event_t *e)
{
    lv_point_t up;
    lv_indev_get_point(lv_indev_active(), &up);
    if (LV_ABS(up.x - s_loc_down.x) > LOC_TAP_SLOP || LV_ABS(up.y - s_loc_down.y) > LOC_TAP_SLOP) {
        ESP_LOGI("robot_ui", "location press ignored (finger slid)");
        return;
    }
    tweet();
    const int i = s_loc_page * LOC_PER_PAGE + (int)(intptr_t)lv_event_get_user_data(e);
    robot_locations_go(i);
    ESP_LOGI("robot_ui", "location %d pressed", i);
}

static void loc_page_cb(lv_event_t *e)
{
    tweet();
    s_loc_page += (int)(intptr_t)lv_event_get_user_data(e);
    if (s_loc_page < 0) {
        s_loc_page = 0;
    }
    locations_update();                     /* clamps to the last page */
}

/* Swipe left / right anywhere on the Locations page: next / previous page.
 * The press is then dropped so the button under the finger never fires. */
static void loc_swipe_cb(lv_event_t *e)
{
    (void)e;
    lv_indev_t *indev = lv_indev_active();
    const lv_dir_t dir = lv_indev_get_gesture_dir(indev);
    if (dir != LV_DIR_LEFT && dir != LV_DIR_RIGHT) {
        return;
    }
    lv_indev_wait_release(indev);
    const int old = s_loc_page;
    s_loc_page += dir == LV_DIR_LEFT ? 1 : -1;
    if (s_loc_page < 0) {
        s_loc_page = 0;
    }
    locations_update();                     /* clamps to the last page */
    if (s_loc_page != old) {
        tweet();
    }
}

static void cancel_cb(lv_event_t *e)
{
    tweet();
    (void)e;
    robot_locations_cancel();
    ESP_LOGI("robot_ui", "cancel pressed");
}

/* Home page: Save Snapshot (the robot's rosbag recorder writes its last
 * few minutes of every topic) and the result line under it. */
#define SNAP_NO_ANSWER_MS 40000     /* the robot gives up after 30 s */
static lv_obj_t *s_snap_btn, *s_snap_lbl;

static void snapshot_cb(lv_event_t *e)
{
    tweet();
    (void)e;
    robot_locations_snapshot();
    ESP_LOGI("robot_ui", "save snapshot pressed");
}

static void snapshot_update(void)
{
    robot_locations_t *l = &s_loc_buf;
    robot_locations_get(l);
    const bool up = ros_link_state() == ROS_LINK_CONNECTED;
    const bool saving = strncmp(l->snapshot, "Snapshot saving", 15) == 0;
    const bool late = l->snap_waiting &&
                      esp_log_timestamp() - l->snap_asked_ms > SNAP_NO_ANSWER_MS;
    const char *text = l->snapshot;
    lv_color_t col = lv_color_white();
    if (!up) {
        text = "";
    } else if (late) {
        text = "Snapshot: no answer from robot";
        col = lv_palette_main(LV_PALETTE_RED);
    } else if (l->snap_waiting && !saving) {
        text = "Snapshot: asking robot...";
        col = lv_palette_main(LV_PALETTE_YELLOW);
    } else if (saving) {
        col = lv_palette_main(LV_PALETTE_YELLOW);
    } else if (strncmp(text, "Snapshot saved", 14) == 0) {
        col = lv_palette_main(LV_PALETTE_GREEN);
    } else if (strncmp(text, "Snapshot failed", 15) == 0) {
        col = lv_palette_main(LV_PALETTE_RED);
    }
    set_text(s_snap_lbl, text);
    set_text_color(s_snap_lbl, col);
    const bool busy = (l->snap_waiting && !late) || saving;
    lv_obj_set_state(s_snap_btn, LV_STATE_DISABLED, !up || busy);
}

/* The same chirp for the two physical buttons (1: sleep on long press,
 * 2: push-to-talk), on each new debounced press. */
static void hw_buttons_tweet(void)
{
    static uint32_t seen[BUTTON_COUNT];
    static bool init;
    for (int i = 0; i < BUTTON_COUNT; i++) {
        button_state_t b;
        buttons_get(i, &b);
        if (init && b.presses != seen[i]) {
            tweet();
        }
        seen[i] = b.presses;
    }
    init = true;
}

static void image_update(void)
{
    static uint32_t shown;
    uint32_t seq;
    const bool ok = ros_link_state() == ROS_LINK_CONNECTED && robot_image_fresh(&seq);
    lv_obj_set_hidden(s_img, !ok);
    if (ok && seq != shown) {
        shown = seq;
        lv_obj_invalidate(s_img);           /* same buffer, new pixels */
    }
}

static void timer_cb(lv_timer_t *t)
{
    (void)t;
    hw_buttons_tweet();
    robot_image_want(s_page == NAV_HOME);
    if (s_page == NAV_STATUS) {
        status_update();
    } else if (s_page == NAV_LOCATIONS) {
        locations_update();
    } else {
        snapshot_update();
        image_update();
    }
    teleop_cmd_t c;
    teleop_get(&c);
    char buf[48];
    snprintf(buf, sizeof(buf), "linear.x   %+.2f m/s", c.linear_x);
    set_text(s_lin, buf);
    snprintf(buf, sizeof(buf), "angular.z  %+.2f rad/s", c.angular_z);
    set_text(s_ang, buf);

    /* Robot state, from its GUI status line. Red "Wait" from power-on until
     * nav2 is up, so also while there is no ROS link. */
    switch (ros_link_state() == ROS_LINK_CONNECTED ? robot_locations_task_state() : ROBOT_NOT_READY) {
    case ROBOT_NOT_READY:
        set_text(s_busy, "Wait");           /* nav2 not up yet */
        set_bg(s_busy, lv_palette_main(LV_PALETTE_RED));
        set_text_color(s_busy, lv_color_white());
        break;
    case ROBOT_BUSY:
        set_text(s_busy, "Busy");
        set_bg(s_busy, lv_palette_main(LV_PALETTE_AMBER));
        set_text_color(s_busy, lv_color_black());
        break;
    default:
        set_text(s_busy, "Idle");
        set_bg(s_busy, lv_palette_lighten(LV_PALETTE_GREEN, 2));
        set_text_color(s_busy, lv_color_black());
        break;
    }

    /* micro-ROS link, compact, in the top bar: green connected, red not */
    char ip[40];
    switch (ros_link_state()) {
    case ROS_LINK_CONNECTED:
        ros_link_agent_ip(ip, sizeof(ip));
        snprintf(buf, sizeof(buf), LV_SYMBOL_OK " ROS %s", ip);
        set_text(s_link, buf);
        set_text_color(s_link, lv_palette_lighten(LV_PALETTE_GREEN, 1));
        break;
    case ROS_LINK_SEARCHING:
        set_text(s_link, LV_SYMBOL_REFRESH " ROS searching");
        set_text_color(s_link, lv_palette_main(LV_PALETTE_RED));
        break;
    default:
        set_text(s_link, LV_SYMBOL_CLOSE " ROS");
        set_text_color(s_link, lv_palette_main(LV_PALETTE_RED));
        break;
    }

    voice_status_t v;
    voice_get(&v);
    lv_palette_t vc = LV_PALETTE_GREY;
    bool show_level = false;
    static char vt[320];        /* "heard" + reply, off the stack */
    switch (v.state) {
    case VOICE_IDLE:
        set_text(s_voice, LV_SYMBOL_AUDIO " Hold the top button to talk");
        break;
    case VOICE_LISTENING: {
        snprintf(vt, sizeof(vt), LV_SYMBOL_AUDIO " Listening  %lu.%lu s",
                              (unsigned long)(v.ms / 1000), (unsigned long)(v.ms % 1000 / 100));
        set_text(s_voice, vt);
        vc = LV_PALETTE_RED;
        show_level = true;
        mic_status_t m;
        mic_get_status(&m);
        if (m.channel >= 0) {
            lv_bar_set_value(s_level, (int)m.rms_hp_db[m.channel], LV_ANIM_OFF);
        }
        break;
    }
    case VOICE_THINKING:
        set_text(s_voice, LV_SYMBOL_AUDIO " Thinking...");
        vc = LV_PALETTE_BLUE;
        break;
    case VOICE_RESULT:
        if (v.status == 2) {
            set_text(s_voice, LV_SYMBOL_AUDIO " Didn't catch that");
            vc = LV_PALETTE_ORANGE;
        } else if (v.status == 3) {
            snprintf(vt, sizeof(vt), LV_SYMBOL_WARNING " %s", v.reply);
            set_text(s_voice, vt);
            vc = LV_PALETTE_ORANGE;
        } else {
            snprintf(vt, sizeof(vt), "\"%s\"\n%s %s", v.heard,
                                  v.status == 0 ? LV_SYMBOL_OK : LV_SYMBOL_CLOSE, v.reply);
            set_text(s_voice, vt);
            vc = v.status == 0 ? LV_PALETTE_GREEN : LV_PALETTE_ORANGE;
        }
        break;
    case VOICE_ERROR:
        snprintf(vt, sizeof(vt), LV_SYMBOL_WARNING " %s", v.reply);
        set_text(s_voice, vt);
        vc = LV_PALETTE_ORANGE;
        break;
    }
    set_text_color(s_voice, lv_palette_main(vc));
    lv_obj_set_hidden(s_level, !show_level);

    wifi_status_t w;
    wifi_get_status(&w);
    wifi_icon_set(s_wifi_icon, w.connected, w.rssi);
    if (!w.configured) {
        set_text(s_wifi, "not configured");
    } else if (w.connected) {
        set_text(s_wifi, w.ip);
    } else {
        set_text(s_wifi, "connecting...");
    }
}

static void test_app_cb(lv_event_t *e)
{
    (void)e;
    appswitch_to(APP_BRINGUP);
}

/* Bottom buttons: one page each. */
static const char *const NAV_TEXT[] = {
    LV_SYMBOL_HOME " Home", LV_SYMBOL_GPS " Locations", LV_SYMBOL_LIST " Status",
};
#define NAV_N (int)(sizeof(NAV_TEXT) / sizeof(NAV_TEXT[0]))
static lv_obj_t *s_nav[NAV_N];

static void nav_cb(lv_event_t *e)
{
    tweet();
    const int idx = (int)(intptr_t)lv_event_get_user_data(e);
    for (int i = 0; i < NAV_N; i++) {
        lv_obj_set_state(s_nav[i], LV_STATE_CHECKED, i == idx);
    }
    s_page = idx;
    lv_obj_set_hidden(s_home, idx != NAV_HOME);
    lv_obj_set_hidden(s_locs, idx != NAV_LOCATIONS);
    lv_obj_set_hidden(s_status, idx != NAV_STATUS);
    if (idx == NAV_STATUS) {
        status_update();
    } else if (idx == NAV_LOCATIONS) {
        locations_update();
    }
    ESP_LOGI("robot_ui", "button: %s", NAV_TEXT[idx] + 4);   /* skip the symbol */
}

/* A page in the same place and size as the home body: a full-width
 * title + note line, then items wrapping in rows. Starts hidden. */
static lv_obj_t *page_create(lv_obj_t *scr, const char *title, lv_obj_t **note)
{
    lv_obj_t *p = lv_obj_create(scr);
    lv_obj_remove_style_all(p);
    lv_obj_set_size(p, LV_PCT(100), 320 - BAR_H - NAV_H);
    lv_obj_align(p, LV_ALIGN_TOP_LEFT, 0, BAR_H);
    lv_obj_set_style_pad_hor(p, 14, 0);
    lv_obj_set_style_pad_top(p, 8, 0);
    lv_obj_set_style_pad_row(p, 6, 0);
    lv_obj_set_style_pad_column(p, 14, 0);
    lv_obj_set_flex_flow(p, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_scrollable(p, false);

    lv_obj_t *head = lv_obj_create(p);
    lv_obj_remove_style_all(head);
    lv_obj_set_size(head, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(head, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(head, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *t = label(head, title);
    lv_obj_set_style_text_font(t, &lv_font_montserrat_20, 0);
    *note = label(head, "");
    lv_obj_set_style_text_color(*note, lv_palette_main(LV_PALETTE_ORANGE), 0);
    lv_obj_set_hidden(p, true);
    return p;
}

/* Locations page: 2 x 2 buttons, filled across then down, and a footer
 * with previous / next and "Page 1 of 2 - 11 places". */
static lv_obj_t *page_button(lv_obj_t *parent, const char *text, int delta)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, 84, 40);
    lv_obj_set_style_pad_ver(b, 0, 0);
    lv_obj_set_style_bg_color(b, lv_palette_main(LV_PALETTE_BLUE), 0);
    lv_obj_add_event_cb(b, loc_page_cb, LV_EVENT_CLICKED, (void *)(intptr_t)delta);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_center(l);
    return b;
}

static void locations_page_create(lv_obj_t *scr)
{
    s_locs = page_create(scr, "Locations", &s_loc_note);
    lv_obj_set_style_pad_row(s_locs, 6, 0);
    /* Header: title, robot status line (shrinks, cut with ...), Cancel. */
    lv_obj_t *head = lv_obj_get_child(s_locs, 0);
    lv_obj_set_style_pad_column(head, 8, 0);
    lv_obj_set_flex_grow(s_loc_note, 1);
    lv_label_set_long_mode(s_loc_note, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_align(s_loc_note, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(s_loc_note, lv_color_white(), 0);
    s_loc_cancel = lv_button_create(head);
    lv_obj_set_size(s_loc_cancel, LV_SIZE_CONTENT, 34);
    lv_obj_set_style_pad_ver(s_loc_cancel, 0, 0);
    lv_obj_set_style_pad_hor(s_loc_cancel, 16, 0);
    lv_obj_add_event_cb(s_loc_cancel, cancel_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *cl = lv_label_create(s_loc_cancel);
    lv_label_set_text(cl, LV_SYMBOL_STOP " Cancel");
    lv_obj_set_style_text_font(cl, &lv_font_montserrat_20, 0);
    lv_obj_center(cl);
    for (int k = 0; k < LOC_PER_PAGE; k++) {
        lv_obj_t *b = lv_button_create(s_locs);
        lv_obj_set_size(b, LV_PCT(48), 54);
        lv_obj_set_style_pad_ver(b, 0, 0);
        lv_obj_set_style_bg_color(b, lv_palette_darken(LV_PALETTE_BLUE_GREY, 1), 0);
        lv_obj_set_style_bg_color(b, lv_palette_main(LV_PALETTE_BLUE), LV_STATE_CHECKED);
        lv_obj_add_event_cb(b, loc_down_cb, LV_EVENT_PRESSED, NULL);
        lv_obj_add_event_cb(b, loc_cb, LV_EVENT_CLICKED, (void *)(intptr_t)k);
        lv_obj_t *l = lv_label_create(b);
        lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_width(l, LV_PCT(100));
        lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_center(l);
        lv_obj_set_hidden(b, true);
        s_loc_btn[k] = b;
        s_loc_lbl[k] = l;
    }

    lv_obj_t *foot = lv_obj_create(s_locs);
    lv_obj_remove_style_all(foot);
    lv_obj_set_size(foot, LV_PCT(100), 40);
    lv_obj_set_style_margin_top(foot, 12, 0);   /* keep the arrows clear of the places */
    lv_obj_set_flex_flow(foot, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(foot, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_loc_prev = page_button(foot, LV_SYMBOL_LEFT, -1);
    s_loc_pages = label(foot, "");
    lv_obj_set_style_text_color(s_loc_pages, lv_palette_lighten(LV_PALETTE_GREY, 1), 0);
    s_loc_next = page_button(foot, LV_SYMBOL_RIGHT, +1);
    lv_obj_set_state(s_loc_next, LV_STATE_DISABLED, true);
    lv_obj_set_hidden(s_loc_prev, true);
    lv_obj_set_hidden(s_loc_next, true);
    lv_obj_set_gesture_bubble(s_locs, false);   /* swipes stop here */
    lv_obj_add_event_cb(s_locs, loc_swipe_cb, LV_EVENT_GESTURE, NULL);
}

/* Status page. */
static void status_page_create(lv_obj_t *scr)
{
    s_status = page_create(scr, "Robot status", &s_st_note);

    /* Column-major, so the order reads down the left column first. */
    static const int ORDER[ROBOT_STATUS_N] = { 0, 4, 1, 5, 2, 6, 3, 7 };
    for (int k = 0; k < ROBOT_STATUS_N; k++) {
        const int i = ORDER[k];
        lv_obj_t *row = lv_obj_create(s_status);
        lv_obj_remove_style_all(row);
        lv_obj_set_size(row, LV_PCT(47), 34);
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_column(row, 10, 0);
        lv_obj_t *dot = lv_obj_create(row);
        lv_obj_remove_style_all(dot);
        lv_obj_set_size(dot, 24, 24);
        lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
        s_st_dot[i] = dot;
        lv_obj_t *l = label(row, robot_status_name(i));
        lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    }
}

static lv_obj_t *label(lv_obj_t *parent, const char *text)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    return l;
}

/* Camera picture: 80 x 60 pixels shown at twice the size in a black frame,
 * "no image" when the robot has nothing recent. */
static void image_create(lv_obj_t *parent)
{
    static lv_image_dsc_t dsc = {
        .header = {
            .magic = LV_IMAGE_HEADER_MAGIC,
            .cf = LV_COLOR_FORMAT_RGB565,
            .w = ROBOT_IMAGE_W,
            .h = ROBOT_IMAGE_H,
            .stride = ROBOT_IMAGE_W * 2,
        },
        .data_size = ROBOT_IMAGE_W * ROBOT_IMAGE_H * 2,
    };
    dsc.data = robot_image_pixels();
    lv_obj_t *f = lv_obj_create(parent);
    lv_obj_remove_style_all(f);
    lv_obj_set_size(f, ROBOT_IMAGE_W * 2, ROBOT_IMAGE_H * 2);
    lv_obj_set_style_bg_opa(f, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(f, lv_color_black(), 0);
    lv_obj_set_scrollable(f, false);
    lv_obj_t *none = label(f, "no image");
    lv_obj_set_style_text_color(none, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_center(none);
    s_img = lv_image_create(f);
    lv_image_set_src(s_img, &dsc);
    lv_image_set_scale(s_img, 2 * LV_SCALE_NONE);
    lv_obj_center(s_img);
    lv_obj_set_hidden(s_img, true);
}

void robot_ui_create(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_pad_all(scr, 0, 0);

    /* ---- top bar ---- */
    lv_obj_t *bar = lv_obj_create(scr);
    lv_obj_remove_style_all(bar);
    lv_obj_set_size(bar, LV_PCT(100), BAR_H);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(bar, lv_palette_darken(LV_PALETTE_BLUE_GREY, 3), 0);
    lv_obj_set_style_pad_left(bar, 10, 0);
    lv_obj_set_style_pad_right(bar, BATTERY_INDICATOR_W, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *title = label(bar, "Jeeves");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    s_busy = label(bar, "");                      /* robot: Wait / Idle / Busy */
    lv_obj_set_style_text_color(s_busy, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_busy, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_busy, 6, 0);
    lv_obj_set_style_pad_hor(s_busy, 8, 0);
    lv_obj_set_style_pad_ver(s_busy, 2, 0);
    s_link = label(bar, "");                      /* micro-ROS link */
    lv_obj_t *net = lv_obj_create(bar);           /* signal icon + IP */
    lv_obj_remove_style_all(net);
    lv_obj_set_size(net, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(net, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(net, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(net, 6, 0);
    s_wifi_icon = wifi_icon_create(net);
    s_wifi = label(net, "");
    lv_obj_set_style_text_color(s_wifi, lv_color_white(), 0);
    battery_indicator_create(BAR_H);

    /* ---- body: cmd_vel + camera left, link + voice right ---- */
    lv_obj_t *body = lv_obj_create(scr);
    s_home = body;
    lv_obj_remove_style_all(body);
    lv_obj_set_size(body, LV_PCT(100), 320 - BAR_H - NAV_H);
    lv_obj_align(body, LV_ALIGN_TOP_LEFT, 0, BAR_H);
    lv_obj_set_style_pad_all(body, 10, 0);
    lv_obj_set_style_pad_column(body, 16, 0);
    lv_obj_set_flex_flow(body, LV_FLEX_FLOW_ROW);

    lv_obj_t *left = lv_obj_create(body);
    lv_obj_remove_style_all(left);
    lv_obj_set_height(left, LV_PCT(100));
    lv_obj_set_flex_grow(left, 1);
    lv_obj_set_flex_flow(left, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(left, 6, 0);

    lv_obj_t *h = label(left, "cmd_vel");
    lv_obj_set_style_text_font(h, &lv_font_montserrat_20, 0);
    s_lin = label(left, "");
    s_ang = label(left, "");
    image_create(left);

    lv_obj_t *col = lv_obj_create(body);
    lv_obj_remove_style_all(col);
    lv_obj_set_height(col, LV_PCT(100));
    lv_obj_set_flex_grow(col, 1);
    lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(col, 6, 0);

    s_voice = label(col, "");
    lv_label_set_long_mode(s_voice, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_width(s_voice, LV_PCT(100));
    s_level = lv_bar_create(col);               /* mic level while listening */
    lv_obj_set_size(s_level, LV_PCT(100), 8);
    lv_bar_set_range(s_level, -70, 0);
    lv_obj_set_style_bg_color(s_level, lv_palette_main(LV_PALETTE_RED), LV_PART_INDICATOR);
    lv_obj_set_hidden(s_level, true);

    lv_obj_t *spacer = lv_obj_create(col);
    lv_obj_remove_style_all(spacer);
    lv_obj_set_flex_grow(spacer, 1);

    s_snap_btn = lv_button_create(col);
    lv_obj_set_width(s_snap_btn, LV_PCT(100));
    lv_obj_set_height(s_snap_btn, 44);
    lv_obj_set_style_bg_color(s_snap_btn, lv_palette_main(LV_PALETTE_BLUE), 0);
    lv_obj_add_event_cb(s_snap_btn, snapshot_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *sl = lv_label_create(s_snap_btn);
    lv_label_set_text(sl, LV_SYMBOL_SAVE " Save Snapshot");
    lv_obj_set_style_text_font(sl, &lv_font_montserrat_20, 0);
    lv_obj_center(sl);
    lv_obj_add_state(s_snap_btn, LV_STATE_DISABLED);
    s_snap_lbl = label(col, "");
    lv_label_set_long_mode(s_snap_lbl, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_snap_lbl, LV_PCT(100));

    /* Long press, so a stray touch while driving can't leave the app. */
    lv_obj_t *btn = lv_button_create(col);
    lv_obj_set_width(btn, LV_PCT(100));
    lv_obj_set_style_bg_color(btn, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_add_event_cb(btn, test_app_cb, LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_t *bl = lv_label_create(btn);
    lv_label_set_text(bl, LV_SYMBOL_SETTINGS " Hold: test app");
    lv_obj_center(bl);
    if (!appswitch_available(APP_BRINGUP)) {
        lv_obj_add_state(btn, LV_STATE_DISABLED);
        lv_label_set_text(bl, "Test app not flashed");
    }

    locations_page_create(scr);
    status_page_create(scr);

    /* ---- bottom: Home / Locations / Status ---- */
    lv_obj_t *nav = lv_obj_create(scr);
    lv_obj_remove_style_all(nav);
    lv_obj_set_size(nav, LV_PCT(100), NAV_H);
    lv_obj_align(nav, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    lv_obj_set_style_pad_hor(nav, 10, 0);
    lv_obj_set_style_pad_bottom(nav, 8, 0);
    lv_obj_set_style_pad_column(nav, 10, 0);
    lv_obj_set_flex_flow(nav, LV_FLEX_FLOW_ROW);
    for (int i = 0; i < NAV_N; i++) {
        lv_obj_t *b = lv_button_create(nav);
        lv_obj_set_height(b, LV_PCT(100));
        lv_obj_set_flex_grow(b, 1);
        lv_obj_set_style_bg_color(b, lv_palette_darken(LV_PALETTE_BLUE_GREY, 1), 0);
        lv_obj_set_style_bg_color(b, lv_palette_main(LV_PALETTE_BLUE), LV_STATE_CHECKED);
        lv_obj_add_event_cb(b, nav_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_t *t = lv_label_create(b);
        lv_label_set_text(t, NAV_TEXT[i]);
        lv_obj_center(t);
        s_nav[i] = b;
    }
    lv_obj_add_state(s_nav[NAV_HOME], LV_STATE_CHECKED);   /* home page first */

    timer_cb(NULL);
    lv_timer_create(timer_cb, 50, NULL);
}
