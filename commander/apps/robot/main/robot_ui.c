/*
 * Robot control screen (480x320 landscape):
 *   top bar   : title, micro-ROS link, Wi-Fi signal + IP, battery (top right)
 *   left      : cmd_vel being commanded
 *   right     : voice status, hold-to-switch to the test app
 *   bottom    : Home / Locations / Status buttons
 */
#include "robot_ui.h"

#include <stdio.h>
#include "esp_log.h"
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
#include "wifi_icon.h"

#define BAR_H    34
#define NAV_H    56             /* bottom button row */

static lv_obj_t *s_wifi_icon;
static lv_obj_t *s_lin, *s_ang, *s_link, *s_wifi, *s_lin_bar, *s_ang_bar, *s_voice, *s_level;

static void timer_cb(lv_timer_t *t)
{
    (void)t;
    teleop_cmd_t c;
    teleop_get(&c);
    char buf[48];
    snprintf(buf, sizeof(buf), "linear.x   %+.2f m/s", c.linear_x);
    lv_label_set_text(s_lin, buf);
    snprintf(buf, sizeof(buf), "angular.z  %+.2f rad/s", c.angular_z);
    lv_label_set_text(s_ang, buf);
    lv_bar_set_value(s_lin_bar, (int)(c.linear_x * 100 / TELEOP_MAX_LIN), LV_ANIM_OFF);
    lv_bar_set_value(s_ang_bar, (int)(-c.angular_z * 100 / TELEOP_MAX_ANG), LV_ANIM_OFF);

    /* micro-ROS link, compact, in the top bar: green connected, red not */
    char ip[40];
    switch (ros_link_state()) {
    case ROS_LINK_CONNECTED:
        ros_link_agent_ip(ip, sizeof(ip));
        lv_label_set_text_fmt(s_link, LV_SYMBOL_OK " ROS %s", ip);
        lv_obj_set_style_text_color(s_link, lv_palette_lighten(LV_PALETTE_GREEN, 1), 0);
        break;
    case ROS_LINK_SEARCHING:
        lv_label_set_text(s_link, LV_SYMBOL_REFRESH " ROS searching");
        lv_obj_set_style_text_color(s_link, lv_palette_main(LV_PALETTE_RED), 0);
        break;
    default:
        lv_label_set_text(s_link, LV_SYMBOL_CLOSE " ROS");
        lv_obj_set_style_text_color(s_link, lv_palette_main(LV_PALETTE_RED), 0);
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
    wifi_icon_set(s_wifi_icon, w.connected, w.rssi);
    if (!w.configured) {
        lv_label_set_text(s_wifi, "not configured");
    } else if (w.connected) {
        lv_label_set_text(s_wifi, w.ip);
    } else {
        lv_label_set_text(s_wifi, "connecting...");
    }
}

static void test_app_cb(lv_event_t *e)
{
    (void)e;
    appswitch_to(APP_BRINGUP);
}

/* Bottom buttons: no screens behind them yet, so only highlight the
 * one pressed. */
static const char *const NAV_TEXT[] = {
    LV_SYMBOL_HOME " Home", LV_SYMBOL_GPS " Locations", LV_SYMBOL_LIST " Status",
};
#define NAV_N (int)(sizeof(NAV_TEXT) / sizeof(NAV_TEXT[0]))
static lv_obj_t *s_nav[NAV_N];

static void nav_cb(lv_event_t *e)
{
    const int idx = (int)(intptr_t)lv_event_get_user_data(e);
    for (int i = 0; i < NAV_N; i++) {
        lv_obj_set_state(s_nav[i], LV_STATE_CHECKED, i == idx);
    }
    ESP_LOGI("robot_ui", "button: %s", NAV_TEXT[idx] + 4);   /* skip the symbol */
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

    /* ---- body: cmd_vel left, link + voice right ---- */
    lv_obj_t *body = lv_obj_create(scr);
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
    s_lin_bar = centre_bar(left);
    s_ang = label(left, "");
    s_ang_bar = centre_bar(left);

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

    timer_cb(NULL);
    lv_timer_create(timer_cb, 50, NULL);
}
