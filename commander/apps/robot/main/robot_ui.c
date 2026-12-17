/*
 * Robot control screen (480x320 landscape):
 *   top bar   : title, robot link + Wi-Fi status, battery (top right)
 *   left      : joystick pad
 *   right     : cmd_vel being commanded, voice status
 *   bottom    : hold-to-switch to the test & bring-up app
 */
#include "robot_ui.h"

#include <stdio.h>
#include "appswitch.h"
#include "battery_indicator.h"
#include "buttons.h"
#include "joystick.h"
#include "lvgl.h"
#include "ros_link.h"
#include "teleop.h"
#include "mic.h"
#include "voice.h"
#include "wifi.h"

#define BAR_H    44
#define PAD      190
#define DOT      22

static lv_obj_t *s_dot, *s_lin, *s_ang, *s_link, *s_wifi, *s_lin_bar, *s_ang_bar, *s_voice, *s_level;

static void timer_cb(lv_timer_t *t)
{
    (void)t;
    joy_state_t j;
    joystick_get(&j);
    const int half = (PAD - DOT) / 2;
    lv_obj_align(s_dot, LV_ALIGN_CENTER, j.x * half / 100, -j.y * half / 100);
    lv_obj_set_style_bg_color(s_dot,
        lv_palette_main(j.pressed ? LV_PALETTE_RED : LV_PALETTE_BLUE), 0);

    teleop_cmd_t c;
    teleop_get(&c);
    char buf[48];
    snprintf(buf, sizeof(buf), "linear.x   %+.2f m/s", c.linear_x);
    lv_label_set_text(s_lin, buf);
    snprintf(buf, sizeof(buf), "angular.z  %+.2f rad/s", c.angular_z);
    lv_label_set_text(s_ang, buf);
    lv_bar_set_value(s_lin_bar, (int)(c.linear_x * 100 / TELEOP_MAX_LIN), LV_ANIM_OFF);
    lv_bar_set_value(s_ang_bar, (int)(-c.angular_z * 100 / TELEOP_MAX_ANG), LV_ANIM_OFF);

    char agent[64];
    ros_link_agent(agent, sizeof(agent));
    switch (ros_link_state()) {
    case ROS_LINK_CONNECTED:
        lv_label_set_text_fmt(s_link, LV_SYMBOL_OK " Robot link: %s, %lu sent",
                              agent, (unsigned long)ros_link_sent());
        lv_obj_set_style_text_color(s_link, lv_palette_main(LV_PALETTE_GREEN), 0);
        break;
    case ROS_LINK_SEARCHING:
        lv_label_set_text(s_link, LV_SYMBOL_REFRESH " Discovering micro-ROS agent...");
        lv_obj_set_style_text_color(s_link, lv_palette_main(LV_PALETTE_ORANGE), 0);
        break;
    default:
        lv_label_set_text(s_link, LV_SYMBOL_WARNING " Robot link: waiting for Wi-Fi");
        lv_obj_set_style_text_color(s_link, lv_palette_main(LV_PALETTE_ORANGE), 0);
        break;
    }

    voice_status_t v;
    voice_get(&v);
    lv_palette_t vc = LV_PALETTE_GREY;
    bool show_level = false;
    switch (v.state) {
    case VOICE_IDLE:
        lv_label_set_text(s_voice, LV_SYMBOL_AUDIO " Hold the top button to talk");
        break;
    case VOICE_LISTENING: {
        lv_label_set_text_fmt(s_voice, LV_SYMBOL_AUDIO " Listening  %lu.%lu s",
                              (unsigned long)(v.ms / 1000), (unsigned long)(v.ms % 1000 / 100));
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
        lv_label_set_text(s_voice, LV_SYMBOL_AUDIO " Thinking...");
        vc = LV_PALETTE_BLUE;
        break;
    case VOICE_RESULT:
        if (v.status == 2) {
            lv_label_set_text(s_voice, LV_SYMBOL_AUDIO " Didn't catch that");
            vc = LV_PALETTE_ORANGE;
        } else if (v.status == 3) {
            lv_label_set_text_fmt(s_voice, LV_SYMBOL_WARNING " %s", v.reply);
            vc = LV_PALETTE_ORANGE;
        } else {
            lv_label_set_text_fmt(s_voice, "\"%s\"\n%s %s", v.heard,
                                  v.status == 0 ? LV_SYMBOL_OK : LV_SYMBOL_CLOSE, v.reply);
            vc = v.status == 0 ? LV_PALETTE_GREEN : LV_PALETTE_ORANGE;
        }
        break;
    case VOICE_ERROR:
        lv_label_set_text_fmt(s_voice, LV_SYMBOL_WARNING " %s", v.reply);
        vc = LV_PALETTE_ORANGE;
        break;
    }
    lv_obj_set_style_text_color(s_voice, lv_palette_main(vc), 0);
    lv_obj_set_hidden(s_level, !show_level);

    wifi_status_t w;
    wifi_get_status(&w);
    if (!w.configured) {
        lv_label_set_text(s_wifi, LV_SYMBOL_WIFI " not configured");
    } else if (w.connected) {
        lv_label_set_text_fmt(s_wifi, LV_SYMBOL_WIFI " %s  %d dBm", w.ip, w.rssi);
    } else {
        lv_label_set_text(s_wifi, LV_SYMBOL_WIFI " connecting...");
    }
}

static void test_app_cb(lv_event_t *e)
{
    (void)e;
    appswitch_to(APP_BRINGUP);
}

static lv_obj_t *label(lv_obj_t *parent, const char *text)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    return l;
}

static lv_obj_t *centre_bar(lv_obj_t *parent)
{
    lv_obj_t *b = lv_bar_create(parent);
    lv_obj_set_size(b, LV_PCT(100), 14);
    lv_bar_set_mode(b, LV_BAR_MODE_SYMMETRICAL);
    lv_bar_set_range(b, -100, 100);
    lv_bar_set_value(b, 0, LV_ANIM_OFF);
    return b;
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
    s_wifi = label(bar, "");
    lv_obj_set_style_text_color(s_wifi, lv_color_white(), 0);
    battery_indicator_create(BAR_H);

    /* ---- body: pad left, status right ---- */
    lv_obj_t *body = lv_obj_create(scr);
    lv_obj_remove_style_all(body);
    lv_obj_set_size(body, LV_PCT(100), 320 - BAR_H);
    lv_obj_align(body, LV_ALIGN_TOP_LEFT, 0, BAR_H);
    lv_obj_set_style_pad_all(body, 10, 0);
    lv_obj_set_style_pad_column(body, 12, 0);
    lv_obj_set_flex_flow(body, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(body, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START);

    lv_obj_t *pad = lv_obj_create(body);
    lv_obj_set_size(pad, PAD, PAD);
    lv_obj_set_scrollable(pad, false);
    lv_obj_set_style_pad_all(pad, 0, 0);
    lv_obj_set_style_radius(pad, PAD / 2, 0);
    s_dot = lv_obj_create(pad);
    lv_obj_remove_style_all(s_dot);
    lv_obj_set_size(s_dot, DOT, DOT);
    lv_obj_set_style_radius(s_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(s_dot, LV_OPA_COVER, 0);
    lv_obj_center(s_dot);

    lv_obj_t *col = lv_obj_create(body);
    lv_obj_remove_style_all(col);
    lv_obj_set_height(col, LV_PCT(100));
    lv_obj_set_flex_grow(col, 1);
    lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(col, 6, 0);

    lv_obj_t *h = label(col, "cmd_vel");
    lv_obj_set_style_text_font(h, &lv_font_montserrat_20, 0);
    s_lin = label(col, "");
    s_lin_bar = centre_bar(col);
    s_ang = label(col, "");
    s_ang_bar = centre_bar(col);
    s_link = label(col, "");
    lv_label_set_long_mode(s_link, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_link, LV_PCT(100));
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

    /* Long press, so a stray touch while driving can't leave the app. */
    lv_obj_t *btn = lv_button_create(col);
    lv_obj_set_width(btn, LV_PCT(100));
    lv_obj_set_style_bg_color(btn, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_add_event_cb(btn, test_app_cb, LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_t *bl = lv_label_create(btn);
    lv_label_set_text(bl, LV_SYMBOL_SETTINGS " Hold: test & bring-up app");
    lv_obj_center(bl);
    if (!appswitch_available(APP_BRINGUP)) {
        lv_obj_add_state(btn, LV_STATE_DISABLED);
        lv_label_set_text(bl, "Test app not flashed");
    }

    timer_cb(NULL);
    lv_timer_create(timer_cb, 50, NULL);
}
