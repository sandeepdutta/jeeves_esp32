#include "battery_indicator.h"

#include "battery.h"


#define BAT_GREEN_PC 50     /* >= : green */
#define BAT_RED_PC   20     /* <  : red, otherwise yellow */
#define BAT_HYST_PC  3      /* colour band hysteresis, avoids flicker */

static lv_obj_t *s_bat_icon, *s_bat_pct;
static volatile int s_pc = -1;

/* Single-cell LiPo resting voltage -> charge %, piecewise linear. */
int battery_lipo_percent(int mv)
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
    int pc = battery_lipo_percent(avg);
    s_pc = pc;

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

int battery_indicator_percent(void)
{
    return s_pc;
}

void battery_indicator_create(int height)
{
    /* Top layer: stays above every tab and screen. */
    lv_obj_t *box = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(box);
    lv_obj_set_size(box, BATTERY_INDICATOR_W, height);
    lv_obj_align(box, LV_ALIGN_TOP_RIGHT, 0, 0);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(box, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(box, 4, 0);

    s_bat_icon = lv_label_create(box);
    s_bat_pct = lv_label_create(box);

    bat_timer_cb(NULL);
    lv_timer_create(bat_timer_cb, 5000, NULL);
}
