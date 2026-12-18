#include "wifi_icon.h"

#define ARCS      3
#define ARC_W     3                  /* stroke width */
#define DOT_R     2
#define HYST_DB   3                  /* step back down only this far below a threshold */

static const int OUTER_R[ARCS] = { 7, 12, 17 };     /* outer edge radius, inner -> outer */
static const int LEVEL_DBM[ARCS] = { -80, -70, -60 }; /* >= this lights arc i */

typedef struct {
    lv_obj_t *arc[ARCS];
    lv_obj_t *dot;
    int level;                       /* -1 = off, 0 = dot only .. 3 = all arcs */
} wifi_icon_t;

static void free_cb(lv_event_t *e)
{
    lv_free(lv_event_get_user_data(e));
}

lv_obj_t *wifi_icon_create(lv_obj_t *parent)
{
    wifi_icon_t *w = lv_malloc_zeroed(sizeof(*w));
    LV_ASSERT_MALLOC(w);
    w->level = -2;                   /* force the first update */

    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_remove_style_all(box);
    lv_obj_set_size(box, WIFI_ICON_W, WIFI_ICON_H);
    lv_obj_set_scrollable(box, false);
    lv_obj_set_clickable(box, false);
    lv_obj_set_user_data(box, w);
    lv_obj_add_event_cb(box, free_cb, LV_EVENT_DELETE, w);

    /* All arcs share one centre: bottom middle, at the dot. */
    const int cx = WIFI_ICON_W / 2, cy = WIFI_ICON_H - DOT_R;
    for (int i = 0; i < ARCS; i++) {
        lv_obj_t *a = lv_arc_create(box);
        lv_obj_remove_style_all(a);
        lv_obj_set_clickable(a, false);
        lv_obj_set_size(a, 2 * OUTER_R[i], 2 * OUTER_R[i]);
        lv_obj_set_pos(a, cx - OUTER_R[i], cy - OUTER_R[i]);
        lv_arc_set_bg_angles(a, 225, 315);             /* 0 = right, clockwise: a fan pointing up */
        lv_obj_set_style_arc_width(a, ARC_W, LV_PART_MAIN);
        lv_obj_set_style_arc_rounded(a, true, LV_PART_MAIN);
        lv_obj_set_style_arc_opa(a, LV_OPA_TRANSP, LV_PART_INDICATOR);
        w->arc[i] = a;
    }
    w->dot = lv_obj_create(box);
    lv_obj_remove_style_all(w->dot);
    lv_obj_set_size(w->dot, 2 * DOT_R + 1, 2 * DOT_R + 1);
    lv_obj_set_pos(w->dot, cx - DOT_R, cy - DOT_R);
    lv_obj_set_style_radius(w->dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(w->dot, LV_OPA_COVER, 0);

    wifi_icon_set(box, false, 0);
    return box;
}

static int level_for(int rssi, int prev)
{
    int lv = 0;
    while (lv < ARCS && rssi >= LEVEL_DBM[lv]) {
        lv++;
    }
    /* Going down a level needs HYST_DB below the threshold. */
    if (prev > lv && prev >= 1 && rssi >= LEVEL_DBM[prev - 1] - HYST_DB) {
        lv = prev;
    }
    return lv;
}

void wifi_icon_set(lv_obj_t *icon, bool connected, int rssi)
{
    wifi_icon_t *w = lv_obj_get_user_data(icon);
    const int lv = connected ? level_for(rssi, w->level < 0 ? 0 : w->level) : -1;
    if (lv == w->level) {
        return;
    }
    w->level = lv;

    const lv_color_t off = lv_palette_darken(LV_PALETTE_GREY, 2);
    lv_color_t on = lv_color_white();
    if (lv == 1) {
        on = lv_palette_main(LV_PALETTE_YELLOW);
    } else if (lv == 0) {
        on = lv_palette_main(LV_PALETTE_RED);
    } else if (lv < 0) {
        on = off;
    }
    for (int i = 0; i < ARCS; i++) {
        lv_obj_set_style_arc_color(w->arc[i], i < lv ? on : off, LV_PART_MAIN);
    }
    lv_obj_set_style_bg_color(w->dot, on, 0);
}
