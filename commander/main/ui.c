#include <inttypes.h>
#include "ui.h"

#include <stdio.h>

#include "audio.h"
#include "battery.h"
#include "board.h"
#include "display.h"
#include "touch_cal.h"
#include "wifi.h"
#include "power.h"
#include "mic.h"
#include "joystick.h"
#include "buttons.h"

#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "lvgl.h"

/* ============================== helpers ================================== */

static lv_obj_t *make_btn(lv_obj_t *parent, const char *text, lv_event_cb_t cb, void *user)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user);
    lv_obj_t *label = lv_label_create(btn);
    lv_label_set_text(label, text);
    lv_obj_center(label);
    return btn;
}

static void column_layout(lv_obj_t *obj)
{
    lv_obj_set_flex_flow(obj, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(obj, 10, 0);
    lv_obj_set_style_pad_all(obj, 10, 0);
}

/* ============================= Screen tab ================================ */

static const struct {
    const char *name;
    uint32_t color;
    uint32_t grad;          /* != color => horizontal gradient */
    bool dark_text;
} COLOR_TESTS[] = {
    {"RED",        0xFF0000, 0xFF0000, false},
    {"GREEN",      0x00FF00, 0x00FF00, true},
    {"BLUE",       0x0000FF, 0x0000FF, false},
    {"WHITE",      0xFFFFFF, 0xFFFFFF, true},
    {"BLACK",      0x000000, 0x000000, false},
    {"GREY RAMP",  0x000000, 0xFFFFFF, false},
};
#define COLOR_TEST_COUNT (sizeof(COLOR_TESTS) / sizeof(COLOR_TESTS[0]))

static lv_obj_t *s_ctest;
static lv_obj_t *s_ctest_label;
static int s_ctest_idx;

static void color_test_apply(void)
{
    const typeof(COLOR_TESTS[0]) *t = &COLOR_TESTS[s_ctest_idx];
    lv_obj_set_style_bg_color(s_ctest, lv_color_hex(t->color), 0);
    lv_obj_set_style_bg_grad_color(s_ctest, lv_color_hex(t->grad), 0);
    lv_obj_set_style_bg_grad_dir(s_ctest, t->grad != t->color ? LV_GRAD_DIR_HOR : LV_GRAD_DIR_NONE, 0);
    lv_obj_set_style_text_color(s_ctest_label, t->dark_text ? lv_color_black() : lv_color_white(), 0);
    lv_label_set_text_fmt(s_ctest_label, "%s\n\n%d / %d - tap for next", t->name,
                          s_ctest_idx + 1, (int)COLOR_TEST_COUNT);
}

static void color_test_click_cb(lv_event_t *e)
{
    (void)e;
    if (++s_ctest_idx >= (int)COLOR_TEST_COUNT) {
        lv_obj_delete(s_ctest);
        s_ctest = NULL;
        return;
    }
    color_test_apply();
}

static void color_test_open_cb(lv_event_t *e)
{
    (void)e;
    s_ctest = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_ctest);
    lv_obj_set_size(s_ctest, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_opa(s_ctest, LV_OPA_COVER, 0);
    lv_obj_set_clickable(s_ctest, true);
    lv_obj_add_event_cb(s_ctest, color_test_click_cb, LV_EVENT_CLICKED, NULL);

    s_ctest_label = lv_label_create(s_ctest);
    lv_obj_set_style_text_font(s_ctest_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_align(s_ctest_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(s_ctest_label);

    s_ctest_idx = 0;
    color_test_apply();
}

static void brightness_cb(lv_event_t *e)
{
    lv_obj_t *slider = lv_event_get_target(e);
    lv_obj_t *label = lv_event_get_user_data(e);
    int v = lv_slider_get_value(slider);
    display_set_brightness(v);
    lv_label_set_text_fmt(label, "Backlight: %d %%", v);
}

static void rotation_cb(lv_event_t *e)
{
    lv_obj_t *dd = lv_event_get_target(e);
    lv_display_set_rotation(display_get(), (lv_display_rotation_t)lv_dropdown_get_selected(dd));
}

static void build_screen_tab(lv_obj_t *tab)
{
    column_layout(tab);

    lv_obj_t *title = lv_label_create(tab);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_label_set_text(title, "ST7796S 320x480 SPI");

    /* Colour-order check: these must read Red / Green / Blue */
    lv_obj_t *row = lv_obj_create(tab);
    lv_obj_remove_style_all(row);
    lv_obj_set_size(row, LV_PCT(100), 50);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(row, 6, 0);
    const uint32_t rgb[] = {0xFF0000, 0x00FF00, 0x0000FF};
    const char *names[] = {"Red", "Green", "Blue"};
    for (int i = 0; i < 3; i++) {
        lv_obj_t *sw = lv_obj_create(row);
        lv_obj_remove_style_all(sw);
        lv_obj_set_flex_grow(sw, 1);
        lv_obj_set_height(sw, LV_PCT(100));
        lv_obj_set_style_radius(sw, 6, 0);
        lv_obj_set_style_bg_opa(sw, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(sw, lv_color_hex(rgb[i]), 0);
        lv_obj_t *l = lv_label_create(sw);
        lv_label_set_text(l, names[i]);
        lv_obj_set_style_text_color(l, i == 1 ? lv_color_black() : lv_color_white(), 0);
        lv_obj_center(l);
    }

    lv_obj_t *btn = make_btn(tab, LV_SYMBOL_IMAGE "  Full-screen colour test", color_test_open_cb, NULL);
    lv_obj_set_width(btn, LV_PCT(100));

    lv_obj_t *bl_label = lv_label_create(tab);
    lv_obj_t *slider = lv_slider_create(tab);
    lv_obj_set_width(slider, LV_PCT(95));
    lv_slider_set_range(slider, 5, 100);
    lv_slider_set_value(slider, 80, LV_ANIM_OFF);
    lv_label_set_text(bl_label, "Backlight: 80 %");
    lv_obj_add_event_cb(slider, brightness_cb, LV_EVENT_VALUE_CHANGED, bl_label);

    lv_obj_t *rot_label = lv_label_create(tab);
    lv_label_set_text(rot_label, "Rotation (degrees):");
    lv_obj_t *dd = lv_dropdown_create(tab);
    lv_dropdown_set_options(dd, "0\n90\n180\n270");
    lv_dropdown_set_selected(dd, lv_display_get_rotation(display_get()));
    lv_obj_add_event_cb(dd, rotation_cb, LV_EVENT_VALUE_CHANGED, NULL);
}

/* ============================== Touch tab ================================ */

#define DOT_COUNT 120
#define DOT_SIZE  8

static lv_obj_t *s_pad;
static lv_obj_t *s_dots[DOT_COUNT];
static int s_dot_next;
static lv_obj_t *s_touch_label;

static void pad_pressing_cb(lv_event_t *e)
{
    (void)e;
    lv_point_t p;
    lv_indev_get_point(lv_indev_active(), &p);
    lv_area_t a;
    lv_obj_get_coords(s_pad, &a);
    if (p.x < a.x1 || p.x > a.x2 || p.y < a.y1 || p.y > a.y2) {
        return;
    }
    lv_obj_t *dot = s_dots[s_dot_next];
    if (!dot) {
        dot = lv_obj_create(s_pad);
        lv_obj_remove_style_all(dot);
        lv_obj_set_size(dot, DOT_SIZE, DOT_SIZE);
        lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(dot, lv_palette_main(LV_PALETTE_ORANGE), 0);
        lv_obj_set_clickable(dot, false);
        lv_obj_set_ignore_layout(dot, true);
        s_dots[s_dot_next] = dot;
    }
    lv_obj_set_pos(dot, p.x - a.x1 - DOT_SIZE / 2, p.y - a.y1 - DOT_SIZE / 2);
    s_dot_next = (s_dot_next + 1) % DOT_COUNT;
}

static void pad_clear_cb(lv_event_t *e)
{
    (void)e;
    for (int i = 0; i < DOT_COUNT; i++) {
        if (s_dots[i]) {
            lv_obj_delete(s_dots[i]);
            s_dots[i] = NULL;
        }
    }
    s_dot_next = 0;
}

static void recal_cb(lv_event_t *e)
{
    (void)e;
    pad_clear_cb(NULL);
    touch_cal_start(NULL);
}

static void touch_timer_cb(lv_timer_t *t)
{
    (void)t;
    uint16_t rx, ry, z;
    bool pressed = touch_cal_get_raw(&rx, &ry, &z);
    lv_point_t p = {0};
    lv_indev_get_point(display_get_touch(), &p);
    lv_label_set_text_fmt(s_touch_label,
                          "%s   raw x:%4u y:%4u z:%4u\nscreen x:%3d y:%3d   %s",
                          pressed ? LV_SYMBOL_OK " pressed" : "released",
                          rx, ry, z, (int)p.x, (int)p.y,
                          touch_cal_is_valid() ? "calibrated" : "NOT calibrated");
}

static void build_touch_tab(lv_obj_t *tab)
{
    column_layout(tab);
    lv_obj_set_scrollable(tab, false);

    s_touch_label = lv_label_create(tab);
    lv_label_set_text(s_touch_label, "Draw in the box below");

    s_pad = lv_obj_create(tab);
    lv_obj_set_width(s_pad, LV_PCT(100));
    lv_obj_set_flex_grow(s_pad, 1);
    lv_obj_set_style_pad_all(s_pad, 0, 0);
    lv_obj_set_style_bg_color(s_pad, lv_color_hex(0x101820), 0);
    lv_obj_set_scrollable(s_pad, false);
    lv_obj_add_event_cb(s_pad, pad_pressing_cb, LV_EVENT_PRESSING, NULL);
    lv_obj_add_event_cb(s_pad, pad_pressing_cb, LV_EVENT_PRESSED, NULL);

    lv_obj_t *row = lv_obj_create(tab);
    lv_obj_remove_style_all(row);
    lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(row, 10, 0);
    lv_obj_t *b1 = make_btn(row, LV_SYMBOL_TRASH " Clear", pad_clear_cb, NULL);
    lv_obj_set_flex_grow(b1, 1);
    lv_obj_t *b2 = make_btn(row, LV_SYMBOL_REFRESH " Calibrate", recal_cb, NULL);
    lv_obj_set_flex_grow(b2, 1);

    lv_timer_create(touch_timer_cb, 100, NULL);
}

/* ============================== Sound tab ================================ */

static lv_obj_t *s_freq_slider;

static void volume_cb(lv_event_t *e)
{
    lv_obj_t *slider = lv_event_get_target(e);
    lv_obj_t *label = lv_event_get_user_data(e);
    int v = lv_slider_get_value(slider);
    audio_set_volume(v);
    lv_label_set_text_fmt(label, LV_SYMBOL_VOLUME_MAX " Volume: %d %%", v);
}

static void freq_cb(lv_event_t *e)
{
    lv_obj_t *slider = lv_event_get_target(e);
    lv_obj_t *label = lv_event_get_user_data(e);
    lv_label_set_text_fmt(label, "Tone frequency: %d Hz", (int)lv_slider_get_value(slider));
}

typedef enum { SND_TONE, SND_BEEP, SND_SWEEP, SND_SCALE, SND_MELODY, SND_NOISE, SND_STOP } snd_t;

static void sound_btn_cb(lv_event_t *e)
{
    switch ((snd_t)(intptr_t)lv_event_get_user_data(e)) {
    case SND_TONE:   audio_play_tone(lv_slider_get_value(s_freq_slider), 1500); break;
    case SND_BEEP:   audio_play_tone(1000, 300); break;
    case SND_SWEEP:  audio_play_sweep(100, 8000, 4000); break;
    case SND_SCALE:  audio_play_scale(); break;
    case SND_MELODY: audio_play_melody(); break;
    case SND_NOISE:  audio_play_noise(1500); break;
    case SND_STOP:   audio_stop(); break;
    }
}

static void build_sound_tab(lv_obj_t *tab)
{
    column_layout(tab);

    lv_obj_t *vol_label = lv_label_create(tab);
    lv_label_set_text_fmt(vol_label, LV_SYMBOL_VOLUME_MAX " Volume: %d %%", audio_get_volume());
    lv_obj_t *vol = lv_slider_create(tab);
    lv_obj_set_width(vol, LV_PCT(95));
    lv_slider_set_range(vol, 0, 100);
    lv_slider_set_value(vol, audio_get_volume(), LV_ANIM_OFF);
    lv_obj_add_event_cb(vol, volume_cb, LV_EVENT_VALUE_CHANGED, vol_label);

    lv_obj_t *freq_label = lv_label_create(tab);
    lv_label_set_text(freq_label, "Tone frequency: 440 Hz");
    s_freq_slider = lv_slider_create(tab);
    lv_obj_set_width(s_freq_slider, LV_PCT(95));
    lv_slider_set_range(s_freq_slider, 100, 5000);
    lv_slider_set_value(s_freq_slider, 440, LV_ANIM_OFF);
    lv_obj_add_event_cb(s_freq_slider, freq_cb, LV_EVENT_VALUE_CHANGED, freq_label);

    lv_obj_t *grid = lv_obj_create(tab);
    lv_obj_remove_style_all(grid);
    lv_obj_set_size(grid, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(grid, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_style_pad_row(grid, 10, 0);
    lv_obj_set_style_pad_column(grid, 10, 0);

    static const struct { const char *text; snd_t id; } BTNS[] = {
        {LV_SYMBOL_PLAY " Play tone",    SND_TONE},
        {LV_SYMBOL_BELL " Beep 1 kHz",   SND_BEEP},
        {"Sweep 100-8k",                 SND_SWEEP},
        {LV_SYMBOL_AUDIO " Scale",       SND_SCALE},
        {LV_SYMBOL_AUDIO " Melody",      SND_MELODY},
        {"White noise",                  SND_NOISE},
        {LV_SYMBOL_STOP " Stop",         SND_STOP},
    };
    for (size_t i = 0; i < sizeof(BTNS) / sizeof(BTNS[0]); i++) {
        lv_obj_t *b = make_btn(grid, BTNS[i].text, sound_btn_cb, (void *)(intptr_t)BTNS[i].id);
        lv_obj_set_width(b, LV_PCT(47));
        lv_obj_set_height(b, 48);
        if (BTNS[i].id == SND_STOP) {
            lv_obj_set_style_bg_color(b, lv_palette_main(LV_PALETTE_RED), 0);
        }
    }
}

/* ================================ Mic tab ================================= */

#define MIC_DB_MIN  -90
#define MIC_DB_MAX  0

static lv_obj_t *s_mic_rms[2], *s_mic_pk[2];
static lv_obj_t *s_mic_label;
static lv_obj_t *s_mic_rec_btn, *s_mic_play_btn;
static float s_mic_hold[2] = { MIC_DB_MIN, MIC_DB_MIN };

static void mic_timer_cb(lv_timer_t *t)
{
    (void)t;
    mic_status_t m;
    mic_get_status(&m);
    const int ch = m.channel < 0 ? 0 : m.channel;
    const float rms[2] = { m.rms_db[ch], m.rms_hp_db[ch] };
    const float pk[2] = { m.peak_db[ch], m.peak_hp_db[ch] };
    for (int b = 0; b < 2; b++) {
        /* peak hold with ~20 dB/s fall */
        s_mic_hold[b] -= 1.0f;
        if (pk[b] > s_mic_hold[b]) {
            s_mic_hold[b] = pk[b];
        }
        lv_bar_set_value(s_mic_rms[b], (int)rms[b], LV_ANIM_OFF);
        lv_bar_set_value(s_mic_pk[b], (int)s_mic_hold[b], LV_ANIM_OFF);
    }
    const char *state;
    if (m.recording) {
        state = "Recording...";
    } else if (audio_is_playing()) {
        state = "Playing back";
    } else if (m.have_rec) {
        state = "Take ready";
    } else {
        state = "Idle";
    }
    lv_label_set_text_fmt(s_mic_label,
        "%s\n"
        "            rms     peak  (dBFS)\n"
        "Unfiltered  %4d    %4d\n"
        "HPF %d Hz  %4d    %4d\n"
        "Rumble removed: %d dB\n"
        "%s  (%d.%d s)",
        !m.ok ? "No signal: check wiring and 3.3 V" :
            (m.channel ? "Mic on second (right) slot" : "Mic on first (left) slot"),
        (int)rms[0], (int)pk[0],
        MIC_HPF_HZ, (int)rms[1], (int)pk[1],
        (int)(rms[0] - rms[1]),
        state, m.rec_ms / 1000, m.rec_ms % 1000 / 100);
    lv_obj_set_state(s_mic_rec_btn, LV_STATE_DISABLED, !m.ok || m.recording);
    lv_obj_set_state(s_mic_play_btn, LV_STATE_DISABLED, !m.have_rec);
}

static void mic_rec_cb(lv_event_t *e)
{
    (void)e;
    mic_record(MIC_REC_MAX_MS);
}

static void mic_play_cb(lv_event_t *e)
{
    (void)e;
    mic_play();
}

static void mic_hpf_cb(lv_event_t *e)
{
    lv_obj_t *sw = lv_event_get_target(e);
    mic_set_hpf(lv_obj_has_state(sw, LV_STATE_CHECKED));
}

static void build_mic_tab(lv_obj_t *tab)
{
    column_layout(tab);
    static const char *NAMES[2] = { "Unfiltered", "High-pass 120 Hz" };
    for (int c = 0; c < 2; c++) {
        lv_obj_t *l = lv_label_create(tab);
        lv_label_set_text(l, NAMES[c]);
        /* RMS bar with a thin peak-hold bar under it */
        s_mic_rms[c] = lv_bar_create(tab);
        lv_obj_set_size(s_mic_rms[c], LV_PCT(100), 22);
        lv_bar_set_range(s_mic_rms[c], MIC_DB_MIN, MIC_DB_MAX);
        lv_bar_set_value(s_mic_rms[c], MIC_DB_MIN, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(s_mic_rms[c], lv_palette_main(LV_PALETTE_GREEN), LV_PART_INDICATOR);
        s_mic_pk[c] = lv_bar_create(tab);
        lv_obj_set_size(s_mic_pk[c], LV_PCT(100), 6);
        lv_bar_set_range(s_mic_pk[c], MIC_DB_MIN, MIC_DB_MAX);
        lv_bar_set_value(s_mic_pk[c], MIC_DB_MIN, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(s_mic_pk[c], lv_palette_main(LV_PALETTE_ORANGE), LV_PART_INDICATOR);
    }
    s_mic_label = lv_label_create(tab);

    lv_obj_t *hrow = lv_obj_create(tab);
    lv_obj_remove_style_all(hrow);
    lv_obj_set_size(hrow, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(hrow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(hrow, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(hrow, 10, 0);
    lv_obj_t *hsw = lv_switch_create(hrow);
    lv_obj_set_state(hsw, LV_STATE_CHECKED, mic_get_hpf());
    lv_obj_add_event_cb(hsw, mic_hpf_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_t *hl = lv_label_create(hrow);
    lv_label_set_text(hl, "Rumble filter on recordings");

    lv_obj_t *row = lv_obj_create(tab);
    lv_obj_remove_style_all(row);
    lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(row, 10, 0);
    s_mic_rec_btn = make_btn(row, LV_SYMBOL_AUDIO " Record 3 s", mic_rec_cb, NULL);
    lv_obj_set_size(s_mic_rec_btn, LV_PCT(48), 48);
    lv_obj_set_style_bg_color(s_mic_rec_btn, lv_palette_main(LV_PALETTE_RED), 0);
    s_mic_play_btn = make_btn(row, LV_SYMBOL_PLAY " Play", mic_play_cb, NULL);
    lv_obj_set_size(s_mic_play_btn, LV_PCT(48), 48);

    mic_timer_cb(NULL);
    lv_timer_create(mic_timer_cb, 50, NULL);
}

/* =============================== Joy tab ================================== */

#define JOY_PAD  220
#define JOY_DOT  24

static lv_obj_t *s_joy_dot, *s_joy_label;

static void joy_timer_cb(lv_timer_t *t)
{
    (void)t;
    joy_state_t j;
    joystick_get(&j);
    const int half = (JOY_PAD - JOY_DOT) / 2;
    lv_obj_align(s_joy_dot, LV_ALIGN_CENTER, j.x * half / 100, -j.y * half / 100);
    lv_obj_set_style_bg_color(s_joy_dot,
        lv_palette_main(j.pressed ? LV_PALETTE_RED : LV_PALETTE_BLUE), 0);
    lv_label_set_text_fmt(s_joy_label,
        "Raw     IO35 %4d  IO39 %4d\n"
        "Centre  IO35 %4d  IO39 %4d\n"
        "Pos     x %4d   y %4d  (%%)\n"
        "Direction: %s\n"
        "Button: %s",
        j.raw_x, j.raw_y, j.center_x, j.center_y, j.x, j.y,
        joystick_dir_name(j.dir), j.pressed ? "PRESSED" : "released");
}

static void joy_recenter_cb(lv_event_t *e)
{
    (void)e;
    joystick_recenter();
}

static void build_joy_tab(lv_obj_t *tab)
{
    column_layout(tab);
    lv_obj_set_flex_align(tab, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *pad = lv_obj_create(tab);
    lv_obj_set_size(pad, JOY_PAD, JOY_PAD);
    lv_obj_set_scrollable(pad, false);
    lv_obj_set_style_pad_all(pad, 0, 0);
    lv_obj_set_style_radius(pad, JOY_PAD / 2, 0);
    /* crosshair */
    lv_obj_t *hl = lv_obj_create(pad);
    lv_obj_remove_style_all(hl);
    lv_obj_set_size(hl, JOY_PAD, 1);
    lv_obj_set_style_bg_opa(hl, LV_OPA_50, 0);
    lv_obj_set_style_bg_color(hl, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_center(hl);
    lv_obj_t *vl = lv_obj_create(pad);
    lv_obj_remove_style_all(vl);
    lv_obj_set_size(vl, 1, JOY_PAD);
    lv_obj_set_style_bg_opa(vl, LV_OPA_50, 0);
    lv_obj_set_style_bg_color(vl, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_center(vl);

    s_joy_dot = lv_obj_create(pad);
    lv_obj_remove_style_all(s_joy_dot);
    lv_obj_set_size(s_joy_dot, JOY_DOT, JOY_DOT);
    lv_obj_set_style_radius(s_joy_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(s_joy_dot, LV_OPA_COVER, 0);
    lv_obj_center(s_joy_dot);

    s_joy_label = lv_label_create(tab);
    lv_obj_t *btn = make_btn(tab, LV_SYMBOL_REFRESH " Re-centre (hands off)", joy_recenter_cb, NULL);
    lv_obj_set_width(btn, LV_PCT(100));

    joy_timer_cb(NULL);
    lv_timer_create(joy_timer_cb, 30, NULL);
}

/* =============================== Btn tab =================================== */

static lv_obj_t *s_btn_box[BUTTON_COUNT], *s_btn_label[BUTTON_COUNT];

static void btn_timer_cb(lv_timer_t *t)
{
    (void)t;
    for (int b = 0; b < BUTTON_COUNT; b++) {
        button_state_t st;
        buttons_get(b, &st);
        lv_obj_set_style_bg_color(s_btn_box[b],
            lv_palette_main(st.pressed ? LV_PALETTE_RED : LV_PALETTE_GREY), 0);
        lv_label_set_text_fmt(s_btn_label[b],
            "Button %d  (IO%d)\n%s\n\nPresses: %" PRIu32 "\nBounces: %" PRIu32 "\nPin: %s",
            b + 1, st.gpio, st.pressed ? "PRESSED" : "released",
            st.presses, st.bounces, st.raw_low ? "LOW" : "high");
    }
}

static void build_btn_tab(lv_obj_t *tab)
{
    lv_obj_set_flex_flow(tab, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(tab, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    for (int b = 0; b < BUTTON_COUNT; b++) {
        s_btn_box[b] = lv_obj_create(tab);
        lv_obj_set_size(s_btn_box[b], LV_PCT(45), LV_PCT(90));
        lv_obj_set_scrollable(s_btn_box[b], false);
        lv_obj_set_style_bg_opa(s_btn_box[b], LV_OPA_COVER, 0);
        s_btn_label[b] = lv_label_create(s_btn_box[b]);
        lv_obj_set_style_text_color(s_btn_label[b], lv_color_white(), 0);
        lv_obj_set_style_text_align(s_btn_label[b], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_center(s_btn_label[b]);
    }
    btn_timer_cb(NULL);
    lv_timer_create(btn_timer_cb, 30, NULL);
}

/* =============================== Info tab ================================ */

static lv_obj_t *s_info_label;
static lv_obj_t *s_wifi_btn;

static void info_timer_cb(lv_timer_t *t)
{
    (void)t;
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash = 0;
    esp_flash_get_size(NULL, &flash);

    int64_t up = esp_timer_get_time() / 1000000;
    int bat = battery_pin_mv();
    float k[6];
    touch_cal_get_coeffs(k);
    wifi_status_t w;
    wifi_get_status(&w);
    if (s_wifi_btn && w.started) {
        lv_obj_set_state(s_wifi_btn, LV_STATE_DISABLED, true);
    }
    char wifi_line[96];
    if (!w.started) {
        snprintf(wifi_line, sizeof(wifi_line), "not started");
    } else if (!w.configured) {
        snprintf(wifi_line, sizeof(wifi_line), "off (no SSID set)");
    } else if (w.connected) {
        snprintf(wifi_line, sizeof(wifi_line), "%s\n  IP %s, %d dBm", w.ssid, w.ip, w.rssi);
    } else {
        snprintf(wifi_line, sizeof(wifi_line), "%s\n  connecting... (drops %d, reason %d)",
                 w.ssid, w.disconnects, w.last_reason);
    }

    lv_label_set_text_fmt(s_info_label,
        "Chip: ESP32 rev v%d.%d, %d cores\n"
        "Flash: %lu MB\n"
        "ESP-IDF: %s\n"
        "LVGL: %d.%d.%d\n"
        "Heap free: %u kB (min %u kB)\n"
        "Largest block: %u kB\n"
        "Uptime: %02d:%02d:%02d (%s)\n"
        "Wi-Fi: %s\n"
        "Display: %dx%d @ %d MHz SPI\n"
        "Audio: %s, volume %d %%\n"
        "Battery pin IO34: %d mV\n"
        "  (~%d mV if 1:%d divider)\n"
        "Touch: %s\n"
        "  x = %.3f rx %+.3f ry %+.0f\n"
        "  y = %.3f rx %+.3f ry %+.0f",
        chip.revision / 100, chip.revision % 100, chip.cores,
        (unsigned long)(flash / (1024 * 1024)),
        esp_get_idf_version(),
        LVGL_VERSION_MAJOR, LVGL_VERSION_MINOR, LVGL_VERSION_PATCH,
        (unsigned)(esp_get_free_heap_size() / 1024),
        (unsigned)(esp_get_minimum_free_heap_size() / 1024),
        (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT) / 1024),
        (int)(up / 3600), (int)(up / 60 % 60), (int)(up % 60),
        power_woke_from_sleep() ? "woke from sleep" : "cold boot",
        wifi_line,
        (int)lv_display_get_horizontal_resolution(display_get()),
        (int)lv_display_get_vertical_resolution(display_get()),
        CONFIG_COMMANDER_LCD_SPI_MHZ,
        audio_is_playing() ? "playing" : "idle", audio_get_volume(),
        bat, bat * BATTERY_DIVIDER, BATTERY_DIVIDER,
        touch_cal_is_valid() ? "calibrated" : "not calibrated",
        (double)k[0], (double)k[1], (double)k[2], (double)k[3], (double)k[4], (double)k[5]);
}

/*
 * Start Wi-Fi with the backlight off: the radio's power-up surge plus the
 * backlight browns out the board on weak USB power. Runs in its own task so
 * the LVGL task isn't blocked.
 */
static void wifi_start_task(void *arg)
{
    (void)arg;
    int prev = display_get_brightness();
    ESP_LOGI("ui", "Wi-Fi start: backlight off");
    display_set_brightness(0);
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI("ui", "Wi-Fi start: init");
    wifi_init();
    vTaskDelay(pdMS_TO_TICKS(2000));
    ESP_LOGI("ui", "Wi-Fi start: backlight restored to %d %%", prev);
    display_set_brightness(prev);
    vTaskDelete(NULL);
}

static void wifi_btn_cb(lv_event_t *e)
{
    wifi_status_t w;
    wifi_get_status(&w);
    if (w.started) {
        return;
    }
    lv_obj_t *btn = lv_event_get_target(e);
    lv_obj_set_state(btn, LV_STATE_DISABLED, true);
    xTaskCreate(wifi_start_task, "wifi_start", 4096, NULL, 5, NULL);
}

static void sleep_btn_cb(lv_event_t *e)
{
    (void)e;
    power_request_sleep();
}

static void build_info_tab(lv_obj_t *tab)
{
    column_layout(tab);
    s_wifi_btn = make_btn(tab, LV_SYMBOL_WIFI " Connect Wi-Fi", wifi_btn_cb, NULL);
    lv_obj_set_width(s_wifi_btn, LV_PCT(100));
    lv_obj_t *sleep_btn = make_btn(tab, LV_SYMBOL_POWER " Sleep (BOOT or button 1 wakes)",
                                   sleep_btn_cb, NULL);
    lv_obj_set_width(sleep_btn, LV_PCT(100));
    s_info_label = lv_label_create(tab);
    info_timer_cb(NULL);
    lv_timer_create(info_timer_cb, 1000, NULL);
}

/* ================================ Root ==================================== */

/* ======================== Battery indicator (top right) =================== */

#define BAT_W        76     /* reserved at the right end of the tab bar */
#define BAT_GREEN_PC 50     /* >= : green */
#define BAT_RED_PC   20     /* <  : red, otherwise yellow */
#define BAT_HYST_PC  3      /* colour band hysteresis, avoids flicker */

static lv_obj_t *s_bat_icon, *s_bat_pct;

/* Single-cell LiPo resting voltage -> charge %, piecewise linear. */
static int lipo_percent(int mv)
{
    static const struct { int mv, pc; } T[] = {
        { 4200, 100 }, { 4100, 90 }, { 4000, 80 }, { 3900, 65 }, { 3800, 50 },
        { 3750, 40 }, { 3700, 30 }, { 3650, 20 }, { 3600, 12 }, { 3500, 5 }, { 3300, 0 },
    };
    const int n = sizeof(T) / sizeof(T[0]);
    if (mv >= T[0].mv) return 100;
    if (mv <= T[n - 1].mv) return 0;
    for (int i = 1; i < n; i++) {
        if (mv >= T[i].mv) {
            return T[i].pc + (mv - T[i].mv) * (T[i - 1].pc - T[i].pc) / (T[i - 1].mv - T[i].mv);
        }
    }
    return 0;
}

static void bat_timer_cb(lv_timer_t *t)
{
    (void)t;
    static int avg = -1;            /* smoothed battery mV */
    static int band = -1;           /* 0 red, 1 yellow, 2 green */
    int pin = battery_pin_mv();
    if (pin < 0) {
        lv_label_set_text(s_bat_pct, "?");
        return;
    }
    int mv = pin * BATTERY_DIVIDER;
    avg = avg < 0 ? mv : (avg * 3 + mv) / 4;
    int pc = lipo_percent(avg);

    /* colour band with hysteresis so it doesn't flicker on a boundary */
    int nb = pc >= BAT_GREEN_PC ? 2 : (pc >= BAT_RED_PC ? 1 : 0);
    if (band < 0 || nb == band) {
        band = nb;
    } else if (nb > band) {
        if (pc >= (band == 0 ? BAT_RED_PC : BAT_GREEN_PC) + BAT_HYST_PC) band = nb;
    } else {
        if (pc < (band == 2 ? BAT_GREEN_PC : BAT_RED_PC) - BAT_HYST_PC) band = nb;
    }
    static const lv_palette_t COL[3] = { LV_PALETTE_RED, LV_PALETTE_YELLOW, LV_PALETTE_GREEN };
    const lv_color_t c = lv_palette_main(COL[band]);

    const char *sym = pc >= 80 ? LV_SYMBOL_BATTERY_FULL
                    : pc >= 55 ? LV_SYMBOL_BATTERY_3
                    : pc >= 30 ? LV_SYMBOL_BATTERY_2
                    : pc >= 10 ? LV_SYMBOL_BATTERY_1 : LV_SYMBOL_BATTERY_EMPTY;
    lv_label_set_text(s_bat_icon, sym);
    lv_label_set_text_fmt(s_bat_pct, "%d%%", pc);
    lv_obj_set_style_text_color(s_bat_icon, c, 0);
    lv_obj_set_style_text_color(s_bat_pct, c, 0);
}

static void build_battery_indicator(lv_obj_t *tv)
{
    /* Keep the tab buttons clear of the indicator. */
    lv_obj_set_style_pad_right(lv_tabview_get_tab_bar(tv), BAT_W, 0);

    /* Top layer: stays above every tab and screen. */
    lv_obj_t *box = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(box);
    lv_obj_set_size(box, BAT_W, 44);
    lv_obj_align(box, LV_ALIGN_TOP_RIGHT, 0, 0);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(box, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(box, 4, 0);

    s_bat_icon = lv_label_create(box);
    s_bat_pct = lv_label_create(box);

    bat_timer_cb(NULL);
    lv_timer_create(bat_timer_cb, 5000, NULL);
}

void ui_create(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_t *tv = lv_tabview_create(scr);
    lv_tabview_set_tab_bar_size(tv, 44);
    /* No swipe between tabs: it would fight with drawing on the touch pad. */
    lv_obj_set_scrollable(lv_tabview_get_content(tv), false);

    build_screen_tab(lv_tabview_add_tab(tv, "Screen"));
    build_touch_tab(lv_tabview_add_tab(tv, "Touch"));
    build_sound_tab(lv_tabview_add_tab(tv, "Sound"));
    build_mic_tab(lv_tabview_add_tab(tv, "Mic"));
    build_joy_tab(lv_tabview_add_tab(tv, "Joy"));
    build_btn_tab(lv_tabview_add_tab(tv, "Btn"));
    build_info_tab(lv_tabview_add_tab(tv, "Info"));
    build_battery_indicator(tv);
}
