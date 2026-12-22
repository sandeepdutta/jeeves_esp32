/*
 * Jeeves Commander robot control app (boots by default).
 * Joystick -> cmd_vel, microphone -> voice commands, screen -> status.
 * Hold button 2 at power-on (or long-press the button on screen) to run the
 * test & bring-up app instead.
 */
#include "appswitch.h"
#include "board.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "jeeves_board.h"
#include "power.h"
#include "robot_image.h"
#include "robot_ui.h"
#include "ros_link.h"
#include "teleop.h"
#include "voice.h"

static const char *TAG = "robot";

static void early(void)
{
    /* Escape hatch: button 2 held at power-on boots the test app. Not on a
     * wake from sleep, where any held button is the wake press. */
    if (!power_woke_from_sleep() && gpio_get_level(BOARD_BTN2) == 0) {
        ESP_LOGW(TAG, "button 2 held at power-on: starting the test app");
        appswitch_to(APP_BRINGUP);
        ESP_LOGE(TAG, "test app not flashed, staying here");
    }
}

static void build_ui(void)
{
    robot_ui_create();
}

void app_main(void)
{
    static const jeeves_start_cfg_t cfg = {
        .name = "robot app",
        .early = early,
        .build_ui = build_ui,
    };
    jeeves_start(&cfg);
    teleop_start();
    ros_link_start();
    voice_start();
    robot_image_start();

    /* Heap watch: LVGL draws from the same heap as Wi-Fi and micro-ROS. */
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        ESP_LOGI(TAG, "heap: free %u, lowest %u, largest block %u bytes",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        /* Unused stack of the big tasks, to size them. */
        static const char *const TASKS[] = { "ros_link", "taskLVGL", "voice", "audio", "mic", "image" };
        for (size_t i = 0; i < sizeof(TASKS) / sizeof(TASKS[0]); i++) {
            TaskHandle_t h = xTaskGetHandle(TASKS[i]);
            if (h) {
                ESP_LOGI(TAG, "  stack unused: %-8s %u bytes", TASKS[i],
                         (unsigned)uxTaskGetStackHighWaterMark(h));
            }
        }
    }
}
