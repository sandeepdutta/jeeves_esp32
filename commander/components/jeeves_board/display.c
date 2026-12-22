#include "display.h"

#include "board.h"
#include "touch_cal.h"

#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_st7796.h"
#include "esp_lcd_touch_xpt2046.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"

static const char *TAG = "display";

#ifdef CONFIG_COMMANDER_LCD_MIRROR_X
#define LCD_MIRROR_X true
#else
#define LCD_MIRROR_X false
#endif
#ifdef CONFIG_COMMANDER_LCD_MIRROR_Y
#define LCD_MIRROR_Y true
#else
#define LCD_MIRROR_Y false
#endif
#ifdef CONFIG_COMMANDER_LCD_INVERT
#define LCD_INVERT true
#else
#define LCD_INVERT false
#endif

/* 320 * 12 * 2 B = 7.7 kB per buffer, x2. LVGL shares the heap with Wi-Fi
 * and micro-ROS: at 40 lines the robot app's Status page ran it dry (garbled
 * screen, agent link lost); 20 -> 12 pays for the camera picture. */
#define LVGL_BUF_LINES   12
#define BL_LEDC_TIMER    LEDC_TIMER_0
#define BL_LEDC_CHANNEL  LEDC_CHANNEL_0
#define BL_LEDC_RES      LEDC_TIMER_10_BIT

static lv_display_t *s_disp;
static lv_indev_t *s_indev;
static int s_brightness;
static esp_lcd_panel_handle_t s_panel;
static esp_lcd_panel_io_handle_t s_touch_io;

static esp_err_t backlight_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = BL_LEDC_RES,
        .timer_num = BL_LEDC_TIMER,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "backlight timer");

    const ledc_channel_config_t channel = {
        .gpio_num = BOARD_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = BL_LEDC_CHANNEL,
        .timer_sel = BL_LEDC_TIMER,
        .duty = 0,                      /* off until the first frame is drawn */
        .hpoint = 0,
    };
    return ledc_channel_config(&channel);
}

void display_set_brightness(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    s_brightness = percent;
    uint32_t duty = ((1u << BL_LEDC_RES) - 1) * (uint32_t)percent / 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, BL_LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, BL_LEDC_CHANNEL);
}

int display_get_brightness(void)
{
    return s_brightness;
}

void display_sleep(void)
{
    ledc_stop(LEDC_LOW_SPEED_MODE, BL_LEDC_CHANNEL, 0);
    s_brightness = 0;
    if (s_panel) {
        esp_lcd_panel_disp_on_off(s_panel, false);   /* DISPOFF */
        esp_lcd_panel_disp_sleep(s_panel, true);     /* SLPIN */
    }
    if (s_touch_io) {
        /* Any conversion command with PD1:PD0 = 00 leaves the XPT2046
         * powered down between conversions with PENIRQ enabled. */
        uint8_t buf[2];
        esp_lcd_panel_io_rx_param(s_touch_io, 0xD0, buf, sizeof(buf));
    }
}

lv_display_t *display_get(void)
{
    return s_disp;
}

lv_indev_t *display_get_touch(void)
{
    return s_indev;
}

/* Called by esp_lcd_touch with averaged raw XPT2046 ADC values (0-4095)
 * while the panel is pressed; converts them to native screen pixels. */
static void touch_process_coordinates(esp_lcd_touch_handle_t tp, uint16_t *x, uint16_t *y,
                                      uint16_t *strength, uint8_t *point_num,
                                      uint8_t max_point_num)
{
    (void)tp;
    (void)max_point_num;
    if (*point_num == 0) {
        return;
    }
    touch_cal_record_raw(x[0], y[0], strength[0]);
    touch_cal_apply(x[0], y[0], &x[0], &y[0]);
    *point_num = 1;
}

esp_err_t display_init(void)
{
    ESP_RETURN_ON_ERROR(backlight_init(), TAG, "backlight");

    /* SPI bus shared by LCD and touch */
    const spi_bus_config_t bus = {
        .sclk_io_num = BOARD_LCD_SCLK,
        .mosi_io_num = BOARD_LCD_MOSI,
        .miso_io_num = BOARD_LCD_MISO,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = BOARD_LCD_H_RES * LVGL_BUF_LINES * sizeof(uint16_t),
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(BOARD_LCD_SPI_HOST, &bus, SPI_DMA_CH_AUTO),
                        TAG, "spi bus");

    /* LCD panel IO + ST7796 driver */
    esp_lcd_panel_io_handle_t lcd_io = NULL;
    const esp_lcd_panel_io_spi_config_t lcd_io_cfg = {
        .cs_gpio_num = BOARD_LCD_CS,
        .dc_gpio_num = BOARD_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = CONFIG_COMMANDER_LCD_SPI_MHZ * 1000 * 1000,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)BOARD_LCD_SPI_HOST,
                                                 &lcd_io_cfg, &lcd_io),
                        TAG, "lcd io");

    esp_lcd_panel_handle_t panel = NULL;
    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = BOARD_LCD_RST,          /* none: driver sends SWRESET */
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7796(lcd_io, &panel_cfg, &panel), TAG, "st7796");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(panel), TAG, "panel reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(panel), TAG, "panel init");
    esp_lcd_panel_invert_color(panel, LCD_INVERT);
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(panel, true), TAG, "panel on");
    s_panel = panel;

    /* Touch: XPT2046 on the same bus, its own CS, ~1 MHz */
    esp_lcd_panel_io_handle_t touch_io = NULL;
    const esp_lcd_panel_io_spi_config_t touch_io_cfg = ESP_LCD_TOUCH_IO_SPI_XPT2046_CONFIG(BOARD_TOUCH_CS);
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)BOARD_LCD_SPI_HOST,
                                                 &touch_io_cfg, &touch_io),
                        TAG, "touch io");
    s_touch_io = touch_io;

    esp_lcd_touch_handle_t touch = NULL;
    const esp_lcd_touch_config_t touch_cfg = {
        .x_max = BOARD_LCD_H_RES,
        .y_max = BOARD_LCD_V_RES,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,      /* polled; PENIRQ (IO36) left unused */
        .process_coordinates = touch_process_coordinates,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_touch_new_spi_xpt2046(touch_io, &touch_cfg, &touch), TAG, "xpt2046");

    /* LVGL */
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_stack = 8192;
    ESP_RETURN_ON_ERROR(lvgl_port_init(&port_cfg), TAG, "lvgl port");

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = lcd_io,
        .panel_handle = panel,
        .buffer_size = BOARD_LCD_H_RES * LVGL_BUF_LINES,
        .double_buffer = true,
        .hres = BOARD_LCD_H_RES,
        .vres = BOARD_LCD_V_RES,
        .monochrome = false,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .rotation = {
            .swap_xy = false,
            .mirror_x = LCD_MIRROR_X,
            .mirror_y = LCD_MIRROR_Y,
        },
        .flags = {
            .buff_dma = true,
            .swap_bytes = true,           /* SPI sends RGB565 big-endian */
        },
    };
    s_disp = lvgl_port_add_disp(&disp_cfg);
    ESP_RETURN_ON_FALSE(s_disp, ESP_FAIL, TAG, "lvgl display");

    const lvgl_port_touch_cfg_t touch_port_cfg = {
        .disp = s_disp,
        .handle = touch,
    };
    s_indev = lvgl_port_add_touch(&touch_port_cfg);
    ESP_RETURN_ON_FALSE(s_indev, ESP_FAIL, TAG, "lvgl touch");

    ESP_LOGI(TAG, "ST7796 %dx%d @ %d MHz, XPT2046 touch ready",
             BOARD_LCD_H_RES, BOARD_LCD_V_RES, CONFIG_COMMANDER_LCD_SPI_MHZ);
    return ESP_OK;
}
