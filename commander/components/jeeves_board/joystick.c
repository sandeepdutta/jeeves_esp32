#include "joystick.h"

#include <math.h>
#include <stdlib.h>

#include "adc1.h"
#include "board.h"
#include "power.h"

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "joy";

#define JOY_ADC_X        ADC_CHANNEL_7      /* IO35 */
#define JOY_ADC_Y        ADC_CHANNEL_3      /* IO39 */
#define POLL_MS          20
#define DEADZONE         10                 /* % of travel */
#define RANGE_GUESS      1700               /* raw counts centre->edge, widened as seen */
#define DIR_THRESHOLD    50                 /* % magnitude to report a direction */
#define DEBOUNCE_POLLS   3
#define LOG_EVERY_MS     1000

/* Axis orientation, relative to the 90-degree landscape screen. The stick
 * is mounted rotated (IO35 pot = up/down, IO39 pot = left/right) and
 * reversed, so both axes are also inverted. */
#define SWAP_XY          true
#define INVERT_X         true
#define INVERT_Y         true

static joy_state_t s_st;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static int s_range[4] = { RANGE_GUESS, RANGE_GUESS, RANGE_GUESS, RANGE_GUESS };  /* -x +x -y +y */
static volatile bool s_recenter = true;

static const char *DIR_NAMES[] = {
    "center", "up", "up-right", "right", "down-right",
    "down", "down-left", "left", "up-left",
};

const char *joystick_dir_name(joy_dir_t d)
{
    return (unsigned)d < sizeof(DIR_NAMES) / sizeof(DIR_NAMES[0]) ? DIR_NAMES[d] : "?";
}

/* Raw offset from centre -> -100..100, widening the side's range if exceeded. */
static int normalise(int d, int *neg_range, int *pos_range)
{
    int *r = d < 0 ? neg_range : pos_range;
    if (abs(d) > *r) {
        *r = abs(d);
    }
    int v = d * 100 / *r;
    if (abs(v) < DEADZONE) {
        return 0;
    }
    /* rescale so output starts at 0 just past the dead zone */
    return (v > 0 ? v - DEADZONE : v + DEADZONE) * 100 / (100 - DEADZONE);
}

static joy_dir_t direction(int x, int y)
{
    if (x * x + y * y < DIR_THRESHOLD * DIR_THRESHOLD) {
        return JOY_CENTER;
    }
    /* 8 sectors of 45 degrees, 0 = up, clockwise */
    float a = atan2f((float)x, (float)y) * 180.0f / (float)M_PI;   /* -180..180, 0 = up */
    if (a < 0) {
        a += 360.0f;
    }
    int sector = (int)((a + 22.5f) / 45.0f) % 8;
    return (joy_dir_t)(JOY_UP + sector);
}

static void joy_task(void *arg)
{
    (void)arg;
    int sw_count = 0;
    bool pressed = false;
    joy_dir_t last_dir = JOY_CENTER;
    bool last_pressed = false;
    int64_t last_log = 0;
    int cx = 2048, cy = 2048;

    while (true) {
        int rx = adc1_read_raw(JOY_ADC_X, 4);
        int ry = adc1_read_raw(JOY_ADC_Y, 4);
        if (rx < 0 || ry < 0) {
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
            continue;
        }
        if (s_recenter) {
            s_recenter = false;
            cx = adc1_read_raw(JOY_ADC_X, 32);
            cy = adc1_read_raw(JOY_ADC_Y, 32);
            ESP_LOGI(TAG, "centre captured: x %d, y %d (raw)", cx, cy);
        }

        /* debounce: level must hold for DEBOUNCE_POLLS polls */
        bool level = gpio_get_level(BOARD_JOY_SW) == 0;
        if (level != pressed) {
            if (++sw_count >= DEBOUNCE_POLLS) {
                pressed = level;
                sw_count = 0;
            }
        } else {
            sw_count = 0;
        }

        int x = normalise(rx - cx, &s_range[0], &s_range[1]);
        int y = normalise(ry - cy, &s_range[2], &s_range[3]);
        if (SWAP_XY) {
            int t = x;
            x = y;
            y = t;
        }
        if (INVERT_X) x = -x;
        if (INVERT_Y) y = -y;
        joy_dir_t dir = direction(x, y);
        if (x || y || pressed) {
            power_note_activity();      /* driving keeps the board awake */
        }

        portENTER_CRITICAL(&s_lock);
        s_st.raw_x = rx;
        s_st.raw_y = ry;
        s_st.center_x = cx;
        s_st.center_y = cy;
        s_st.x = x;
        s_st.y = y;
        s_st.pressed = pressed;
        s_st.dir = dir;
        portEXIT_CRITICAL(&s_lock);

        int64_t now = esp_log_timestamp();
        if (dir != last_dir || pressed != last_pressed || now - last_log >= LOG_EVERY_MS) {
            ESP_LOGI(TAG, "raw IO35 %4d IO39 %4d | x %4d y %4d | %-10s | %s | range -x %d +x %d -y %d +y %d",
                     rx, ry, x, y, joystick_dir_name(dir), pressed ? "PRESSED" : "released",
                     s_range[0], s_range[1], s_range[2], s_range[3]);
            last_dir = dir;
            last_pressed = pressed;
            last_log = now;
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

esp_err_t joystick_init(void)
{
    ESP_RETURN_ON_ERROR(adc1_add_channel(JOY_ADC_X), TAG, "adc x");
    ESP_RETURN_ON_ERROR(adc1_add_channel(JOY_ADC_Y), TAG, "adc y");
    const gpio_config_t sw = {
        .pin_bit_mask = 1ULL << BOARD_JOY_SW,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&sw), TAG, "sw gpio");
    BaseType_t ok = xTaskCreate(joy_task, "joy", 3072, NULL, 4, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_LOGI(TAG, "joystick: IO%d, IO%d, SW IO%d%s", BOARD_JOY_X, BOARD_JOY_Y, BOARD_JOY_SW,
             SWAP_XY ? " (axes swapped: IO35 = up/down)" : "");
    return ESP_OK;
}

void joystick_get(joy_state_t *st)
{
    portENTER_CRITICAL(&s_lock);
    *st = s_st;
    portEXIT_CRITICAL(&s_lock);
}

void joystick_recenter(void)
{
    s_recenter = true;
}
