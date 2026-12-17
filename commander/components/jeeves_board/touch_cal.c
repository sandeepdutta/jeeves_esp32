#include "touch_cal.h"

#include <math.h>
#include <stdio.h>

#include "board.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

static const char *TAG = "touch_cal";

#define NVS_NAMESPACE      "touch"
#define NVS_KEY            "cal"
#define CAL_VERSION        1
#define PRESS_TIMEOUT_US   100000   /* no sample for this long = released */
#define MIN_SAMPLES        4
#define VERIFY_MAX_ERR_PX  25.0f

typedef struct {
    uint32_t version;
    float k[6];
} cal_blob_t;

/* Default before calibration: raw 0..4095 spread linearly over the screen. */
static float s_k[6] = {
    BOARD_LCD_H_RES / 4096.0f, 0, 0,
    0, BOARD_LCD_V_RES / 4096.0f, 0,
};
static bool s_valid;

static volatile uint16_t s_raw_x, s_raw_y, s_raw_z;
static volatile int64_t s_raw_time_us;
static volatile uint32_t s_raw_seq;

/* ------------------------------------------------------------------------ */

bool touch_cal_is_valid(void)
{
    return s_valid;
}

void touch_cal_get_coeffs(float k[6])
{
    for (int i = 0; i < 6; i++) {
        k[i] = s_k[i];
    }
}

bool touch_cal_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    cal_blob_t blob;
    size_t len = sizeof(blob);
    esp_err_t err = nvs_get_blob(h, NVS_KEY, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob) || blob.version != CAL_VERSION) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        if (!isfinite(blob.k[i])) {
            return false;
        }
        s_k[i] = blob.k[i];
    }
    s_valid = true;
    ESP_LOGI(TAG, "loaded: x=%.4f*rx%+.4f*ry%+.1f  y=%.4f*rx%+.4f*ry%+.1f",
             s_k[0], s_k[1], s_k[2], s_k[3], s_k[4], s_k[5]);
    return true;
}

static void cal_save(void)
{
    cal_blob_t blob = { .version = CAL_VERSION };
    for (int i = 0; i < 6; i++) {
        blob.k[i] = s_k[i];
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY, &blob, sizeof(blob));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "saving calibration failed: %s", esp_err_to_name(err));
    }
}

static void map_f(float rx, float ry, float *x, float *y)
{
    *x = s_k[0] * rx + s_k[1] * ry + s_k[2];
    *y = s_k[3] * rx + s_k[4] * ry + s_k[5];
}

void touch_cal_apply(uint16_t raw_x, uint16_t raw_y, uint16_t *x, uint16_t *y)
{
    float fx, fy;
    map_f(raw_x, raw_y, &fx, &fy);
    if (fx < 0) fx = 0;
    if (fy < 0) fy = 0;
    if (fx > BOARD_LCD_H_RES - 1) fx = BOARD_LCD_H_RES - 1;
    if (fy > BOARD_LCD_V_RES - 1) fy = BOARD_LCD_V_RES - 1;
    *x = (uint16_t)lroundf(fx);
    *y = (uint16_t)lroundf(fy);
}

void touch_cal_record_raw(uint16_t raw_x, uint16_t raw_y, uint16_t z)
{
    s_raw_x = raw_x;
    s_raw_y = raw_y;
    s_raw_z = z;
    s_raw_time_us = esp_timer_get_time();
    s_raw_seq++;
}

bool touch_cal_get_raw(uint16_t *raw_x, uint16_t *raw_y, uint16_t *z)
{
    if (raw_x) *raw_x = s_raw_x;
    if (raw_y) *raw_y = s_raw_y;
    if (z) *z = s_raw_z;
    return (esp_timer_get_time() - s_raw_time_us) < PRESS_TIMEOUT_US;
}

/* Solve screen = k * [rx ry 1] for 3 point pairs (Cramer's rule). */
static bool cal_solve(const float sx[3], const float sy[3],
                      const float rx[3], const float ry[3], float k[6])
{
    float det = rx[0] * (ry[1] - ry[2]) - ry[0] * (rx[1] - rx[2]) + (rx[1] * ry[2] - rx[2] * ry[1]);
    if (fabsf(det) < 1000.0f) {
        return false;       /* points (nearly) collinear in raw space */
    }
    const float *s[2] = { sx, sy };
    for (int i = 0; i < 2; i++) {
        const float *v = s[i];
        k[i * 3 + 0] = (v[0] * (ry[1] - ry[2]) - ry[0] * (v[1] - v[2]) + (v[1] * ry[2] - v[2] * ry[1])) / det;
        k[i * 3 + 1] = (rx[0] * (v[1] - v[2]) - v[0] * (rx[1] - rx[2]) + (rx[1] * v[2] - rx[2] * v[1])) / det;
        k[i * 3 + 2] = (rx[0] * (ry[1] * v[2] - ry[2] * v[1]) - ry[0] * (rx[1] * v[2] - rx[2] * v[1])
                        + v[0] * (rx[1] * ry[2] - rx[2] * ry[1])) / det;
    }
    return true;
}

/* ---------------------------- calibration UI ---------------------------- */

/* Three fit points + one verification point, in native portrait pixels. */
static const int16_t TARGETS[4][2] = {
    { BOARD_LCD_H_RES * 1 / 10, BOARD_LCD_V_RES * 1 / 10 },
    { BOARD_LCD_H_RES * 9 / 10, BOARD_LCD_V_RES * 5 / 10 },
    { BOARD_LCD_H_RES * 5 / 10, BOARD_LCD_V_RES * 9 / 10 },
    { BOARD_LCD_H_RES * 2 / 10, BOARD_LCD_V_RES * 7 / 10 },
};

typedef enum { ST_WAIT_RELEASE, ST_WAIT_PRESS, ST_SAMPLING } cal_state_t;

static struct {
    lv_obj_t *screen;
    lv_obj_t *prev_screen;
    lv_display_rotation_t prev_rotation;
    lv_obj_t *hline, *vline, *ring;
    lv_obj_t *label;
    lv_timer_t *timer;
    touch_cal_done_cb_t done_cb;
    cal_state_t state;
    int step;
    uint32_t last_seq;
    int64_t release_since_us;
    uint32_t n;
    float sum_x, sum_y;
    float raw_x[4], raw_y[4];
} C;

static void show_target(int step)
{
    int x = TARGETS[step][0];
    int y = TARGETS[step][1];
    lv_obj_set_pos(C.hline, x - 15, y);
    lv_obj_set_pos(C.vline, x, y - 15);
    lv_obj_set_pos(C.ring, x - 10, y - 10);
    lv_label_set_text_fmt(C.label, "Touch calibration\n\n%s %d of 4:\npress and hold the centre\nof the cross, then release.",
                          step < 3 ? "Point" : "Check point", step + 1);
}

static void cal_finish(void)
{
    lv_timer_delete(C.timer);
    C.timer = NULL;
    lv_display_t *disp = lv_obj_get_display(C.screen);
    lv_display_set_rotation(disp, C.prev_rotation);
    lv_screen_load(C.prev_screen);
    lv_obj_delete(C.screen);
    C.screen = NULL;
    if (C.done_cb) {
        C.done_cb();
    }
}

static void cal_point_done(float rx, float ry)
{
    C.raw_x[C.step] = rx;
    C.raw_y[C.step] = ry;
    ESP_LOGI(TAG, "point %d (%d,%d) raw (%.0f,%.0f)", C.step,
             TARGETS[C.step][0], TARGETS[C.step][1], rx, ry);

    if (C.step == 2) {
        float sx[3], sy[3], k[6];
        for (int i = 0; i < 3; i++) {
            sx[i] = TARGETS[i][0];
            sy[i] = TARGETS[i][1];
        }
        if (!cal_solve(sx, sy, C.raw_x, C.raw_y, k)) {
            ESP_LOGW(TAG, "degenerate points, restarting");
            C.step = 0;
            show_target(0);
            return;
        }
        for (int i = 0; i < 6; i++) {
            s_k[i] = k[i];
        }
    } else if (C.step == 3) {
        float x, y;
        map_f(rx, ry, &x, &y);
        float err = hypotf(x - TARGETS[3][0], y - TARGETS[3][1]);
        ESP_LOGI(TAG, "check point error %.1f px", err);
        if (err > VERIFY_MAX_ERR_PX) {
            ESP_LOGW(TAG, "calibration check failed, restarting");
            C.step = 0;
            show_target(0);
            lv_label_set_text(C.label, "Check failed - let's try again.\n\nPoint 1 of 4:\npress and hold the centre\nof the cross, then release.");
            return;
        }
        s_valid = true;
        cal_save();
        ESP_LOGI(TAG, "saved: x=%.4f*rx%+.4f*ry%+.1f  y=%.4f*rx%+.4f*ry%+.1f",
                 s_k[0], s_k[1], s_k[2], s_k[3], s_k[4], s_k[5]);
        cal_finish();
        return;
    }
    C.step++;
    show_target(C.step);
}

static void cal_timer_cb(lv_timer_t *t)
{
    (void)t;
    uint16_t rx, ry;
    bool pressed = touch_cal_get_raw(&rx, &ry, NULL);
    uint32_t seq = s_raw_seq;
    int64_t now = esp_timer_get_time();

    switch (C.state) {
    case ST_WAIT_RELEASE:
        /* require 300 ms without touch before accepting the next point */
        if (pressed) {
            C.release_since_us = now;
        } else if (now - C.release_since_us > 300000) {
            C.state = ST_WAIT_PRESS;
        }
        break;

    case ST_WAIT_PRESS:
        if (pressed) {
            C.state = ST_SAMPLING;
            C.n = 0;
            C.sum_x = C.sum_y = 0;
            C.last_seq = seq;   /* skip the first sample: it settles poorly */
            lv_obj_set_style_border_color(C.ring, lv_palette_main(LV_PALETTE_GREEN), 0);
        }
        break;

    case ST_SAMPLING:
        if (seq != C.last_seq) {
            C.last_seq = seq;
            C.sum_x += rx;
            C.sum_y += ry;
            C.n++;
        }
        if (!pressed) {
            lv_obj_set_style_border_color(C.ring, lv_palette_main(LV_PALETTE_RED), 0);
            C.state = ST_WAIT_RELEASE;
            C.release_since_us = now;
            if (C.n >= MIN_SAMPLES) {
                cal_point_done(C.sum_x / C.n, C.sum_y / C.n);
            }
        }
        break;
    }
}

static lv_obj_t *make_rect(lv_obj_t *parent, int w, int h)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(o, lv_color_white(), 0);
    lv_obj_set_clickable(o, false);
    return o;
}

void touch_cal_start(touch_cal_done_cb_t done_cb)
{
    if (C.screen) {
        return;     /* already running */
    }
    lv_display_t *disp = lv_display_get_default();
    C.done_cb = done_cb;
    C.prev_screen = lv_screen_active();
    C.prev_rotation = lv_display_get_rotation(disp);
    lv_display_set_rotation(disp, LV_DISPLAY_ROTATION_0);   /* targets are in native coords */

    C.screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(C.screen, lv_color_black(), 0);
    lv_obj_set_scrollable(C.screen, false);

    C.label = lv_label_create(C.screen);
    lv_obj_set_style_text_color(C.label, lv_color_white(), 0);
    lv_obj_set_style_text_align(C.label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(C.label, LV_ALIGN_CENTER, 0, -60);

    C.hline = make_rect(C.screen, 31, 1);
    C.vline = make_rect(C.screen, 1, 31);
    C.ring = lv_obj_create(C.screen);
    lv_obj_remove_style_all(C.ring);
    lv_obj_set_size(C.ring, 21, 21);
    lv_obj_set_style_radius(C.ring, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(C.ring, 2, 0);
    lv_obj_set_style_border_color(C.ring, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_set_clickable(C.ring, false);

    C.step = 0;
    C.state = ST_WAIT_RELEASE;
    C.release_since_us = esp_timer_get_time();
    show_target(0);

    lv_screen_load(C.screen);
    C.timer = lv_timer_create(cal_timer_cb, 10, NULL);
    ESP_LOGI(TAG, "calibration started");
}
