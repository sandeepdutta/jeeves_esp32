#include "teleop.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "joystick.h"

static const char *TAG = "teleop";

static teleop_cmd_t s_cmd;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

/*
 * Progressive ("expo") stick response, as on RC transmitters:
 *   out = x * (1 - e + e * x^2),   x, out in -1..1, e = expo 0..1
 * Slope at the centre is 1 - e (fine control for small moves), full stick
 * still gives full speed. With e = 0.7: 25 % stick -> 8 %, 50 % -> 24 %,
 * 75 % -> 52 %.
 */
static float expo(int percent, int expo_pc)
{
    const float e = expo_pc / 100.0f;
    const float x = percent / 100.0f;
    return x * (1.0f - e + e * x * x);
}

static void teleop_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    teleop_cmd_t prev = { 0 };
    while (true) {
        joy_state_t j;
        joystick_get(&j);
        teleop_cmd_t c = {
            .linear_x = TELEOP_MAX_LIN * expo(j.y, CONFIG_COMMANDER_STICK_EXPO),
            .angular_z = -TELEOP_MAX_ANG * expo(j.x, CONFIG_COMMANDER_STICK_EXPO_TURN),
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
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1000 / TELEOP_HZ));
    }
}

void teleop_start(void)
{
    xTaskCreate(teleop_task, "teleop", 3072, NULL, 5, NULL);
    ESP_LOGI(TAG, "cmd_vel preview at %d Hz, max %.2f m/s, %.2f rad/s, expo %d %% / turn %d %% "
             "(sent by ros_link)", TELEOP_HZ, TELEOP_MAX_LIN, TELEOP_MAX_ANG,
             CONFIG_COMMANDER_STICK_EXPO, CONFIG_COMMANDER_STICK_EXPO_TURN);
}

void teleop_get(teleop_cmd_t *cmd)
{
    portENTER_CRITICAL(&s_lock);
    *cmd = s_cmd;
    portEXIT_CRITICAL(&s_lock);
}
