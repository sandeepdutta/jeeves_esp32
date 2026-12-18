#include "logo.h"

#define C_TILE  0xE8E8E8
#define C_EDGE  0x042433
#define C_INK   0x101010
#define C_RED   0xE0201B

/* Geometry in native (242 x 268) pixels. */
#define STROKE      17
#define TOP         18
#define FOOT        250
#define H_STEM_X    38          /* left stem of the H */
#define MID_STEM_X  125         /* right stem of the H = stem of the R */
#define BAR_Y       124         /* H crossbar */
#define BOWL_CX     158         /* R bowl: half ring, centre and outer radius */
#define BOWL_CY     78
#define BOWL_R      60
#define RED_W       14
#define RED_H       38

typedef struct {
    lv_point_precise_t leg[2];
} logo_mem_t;

static float s_k;               /* scale while building */

static int S(int v) { return (int)(v * s_k + 0.5f); }

static lv_obj_t *rect(lv_obj_t *p, int x, int y, int w, int h, uint32_t col, int r)
{
    lv_obj_t *o = lv_obj_create(p);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, S(x), S(y));
    lv_obj_set_size(o, S(w) > 0 ? S(w) : 1, S(h) > 0 ? S(h) : 1);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(o, lv_color_hex(col), 0);
    lv_obj_set_style_radius(o, r, 0);
    return o;
}

static void free_cb(lv_event_t *e)
{
    lv_free(lv_event_get_user_data(e));
}

lv_obj_t *logo_create(lv_obj_t *parent, float scale)
{
    s_k = scale;
    logo_mem_t *m = lv_malloc_zeroed(sizeof(*m));
    LV_ASSERT_MALLOC(m);

    lv_obj_t *tile = lv_obj_create(parent);
    lv_obj_remove_style_all(tile);
    lv_obj_set_size(tile, S(LOGO_W), S(LOGO_H));
    lv_obj_set_scrollable(tile, false);
    lv_obj_set_clickable(tile, false);
    lv_obj_set_style_bg_opa(tile, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(tile, lv_color_hex(C_TILE), 0);
    lv_obj_set_style_radius(tile, S(40), 0);
    lv_obj_set_style_border_width(tile, S(2) > 0 ? S(2) : 1, 0);
    lv_obj_set_style_border_color(tile, lv_color_hex(C_EDGE), 0);
    lv_obj_set_style_clip_corner(tile, true, 0);
    lv_obj_add_event_cb(tile, free_cb, LV_EVENT_DELETE, m);
    /* children are placed in tile coordinates, border included */
    lv_obj_set_style_pad_all(tile, 0, 0);

    /* H: left stem, crossbar; shared stem */
    rect(tile, H_STEM_X, TOP, STROKE, FOOT - TOP, C_INK, 0);
    rect(tile, H_STEM_X + STROKE, BAR_Y, MID_STEM_X - H_STEM_X - STROKE, STROKE, C_INK, 0);
    rect(tile, MID_STEM_X, TOP, STROKE, FOOT - TOP, C_INK, 0);

    /* R bowl: straight top and bottom from the stem to the centre line,
     * then a half ring on the right. */
    const int stem_r = MID_STEM_X + STROKE;
    rect(tile, stem_r, BOWL_CY - BOWL_R, BOWL_CX - stem_r, STROKE, C_INK, 0);
    rect(tile, stem_r, BOWL_CY + BOWL_R - STROKE, BOWL_CX - stem_r, STROKE, C_INK, 0);
    lv_obj_t *bowl = lv_arc_create(tile);
    lv_obj_remove_style_all(bowl);
    lv_obj_set_clickable(bowl, false);
    lv_obj_set_pos(bowl, S(BOWL_CX - BOWL_R), S(BOWL_CY - BOWL_R));
    lv_obj_set_size(bowl, S(2 * BOWL_R), S(2 * BOWL_R));
    lv_arc_set_bg_angles(bowl, 270, 90);            /* right half, through 0 = east */
    lv_obj_set_style_arc_width(bowl, S(STROKE), LV_PART_MAIN);
    lv_obj_set_style_arc_color(bowl, lv_color_hex(C_INK), LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(bowl, false, LV_PART_MAIN);
    lv_obj_set_style_arc_opa(bowl, LV_OPA_TRANSP, LV_PART_INDICATOR);

    /* R leg: from under the bowl down to the right */
    m->leg[0] = (lv_point_precise_t){ S(stem_r + 8), S(BOWL_CY + BOWL_R - STROKE / 2) };
    m->leg[1] = (lv_point_precise_t){ S(220), S(238) };   /* same slope, ~20 % longer */
    lv_obj_t *leg = lv_line_create(tile);
    lv_obj_remove_style_all(leg);
    lv_obj_set_size(leg, S(LOGO_W), S(LOGO_H));
    lv_line_set_points(leg, m->leg, 2);
    lv_obj_set_style_line_width(leg, S(STROKE), 0);
    lv_obj_set_style_line_color(leg, lv_color_hex(C_INK), 0);

    /* red blocks at the foot of the stems: left of the H, right of the R */
    rect(tile, H_STEM_X - RED_W - 3, FOOT - RED_H, RED_W, RED_H, C_RED, S(3));
    rect(tile, MID_STEM_X + STROKE + 3, FOOT - RED_H, RED_W, RED_H, C_RED, S(3));
    return tile;
}
