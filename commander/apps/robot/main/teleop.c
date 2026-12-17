#include "teleop.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "joystick.h"

static const char *TAG = "teleop";

static teleop_cmd_t s_cmd;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static void teleop_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    teleop_cmd_t prev = { 0 };
    while (true) {
        joy_state_t j;
        joystick_get(&j);
        teleop_cmd_t c = {
            .linear_x = TELEOP_MAX_LIN * j.y / 100.0f,
            .angular_z = -TELEOP_MAX_ANG * j.x / 100.0f,
        };
        portENTER_CRITICAL(&s_lock);
        c.seq = s_cmd.seq + 1;
        s_cmd = c;
        portEXIT_CRITICAL(&s_lock);

        /* Log only on change, so a parked stick stays quiet. */
        if (c.linear_x != prev.linear_x || c.angular_z != prev.angular_z) {
            ESP_LOGD(TAG, "cmd_vel lin %.2f ang %.2f", c.linear_x, c.angular_z);
            prev = c;
        }
        /* TODO: publish to the robot (micro-ROS / rosbridge / UDP). */
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1000 / TELEOP_HZ));
    }
}

void teleop_start(void)
{
    xTaskCreate(teleop_task, "teleop", 3072, NULL, 5, NULL);
    ESP_LOGI(TAG, "cmd_vel preview at %d Hz, max %.2f m/s, %.2f rad/s (not sent yet)",
             TELEOP_HZ, TELEOP_MAX_LIN, TELEOP_MAX_ANG);
}

void teleop_get(teleop_cmd_t *cmd)
{
    portENTER_CRITICAL(&s_lock);
    *cmd = s_cmd;
    portEXIT_CRITICAL(&s_lock);
}
