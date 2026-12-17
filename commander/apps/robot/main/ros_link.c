#include "ros_link.h"

#include <geometry_msgs/msg/twist.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "teleop.h"
#include "wifi.h"

static const char *TAG = "ros_link";

#define NODE_NAME       "jeeves_commander"
#define TOPIC_CMD_VEL   "cmd_vel"
#define STOP_REPEATS    5        /* zeros sent after release (250 ms): a lost one can't leave the robot moving */
#define PING_EVERY_S    1        /* agent liveness check while connected */
#define PING_MISSES     3        /* consecutive misses = link lost */
#define STACK_BYTES     12288

/* Cleanup results are ignored on purpose: the agent may already be gone. */
#define IGNORE_RET(call) do { rcl_ret_t r_ = (call); (void)r_; } while (0)

static volatile ros_link_state_t s_state = ROS_LINK_NO_WIFI;
static volatile uint32_t s_sent;

static bool wifi_up(void)
{
    wifi_status_t w;
    wifi_get_status(&w);
    return w.connected;
}

/* One session: connect, publish until the agent or Wi-Fi goes away. */
static void session(void)
{
    rcl_allocator_t alloc = rcl_get_default_allocator();
    rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&opts, alloc) != RCL_RET_OK) {
        ESP_LOGE(TAG, "init options failed");
        return;
    }
    rmw_init_options_t *rmw_opts = rcl_init_options_get_rmw_init_options(&opts);
    rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_opts);

    /* Cheap probe first, so a missing agent doesn't cost a full init. */
    if (rmw_uros_ping_agent_options(300, 1, rmw_opts) != RMW_RET_OK) {
        IGNORE_RET(rcl_init_options_fini(&opts));
        return;
    }

    rclc_support_t support;
    if (rclc_support_init_with_options(&support, 0, NULL, &opts, &alloc) != RCL_RET_OK) {
        ESP_LOGW(TAG, "session init failed: %s", rcl_get_error_string().str);
        rcl_reset_error();
        IGNORE_RET(rcl_init_options_fini(&opts));
        return;
    }
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_publisher_t pub = rcl_get_zero_initialized_publisher();
    bool node_ok = rclc_node_init_default(&node, NODE_NAME, "", &support) == RCL_RET_OK;
    bool pub_ok = node_ok && rclc_publisher_init_best_effort(
        &pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        TOPIC_CMD_VEL) == RCL_RET_OK;

    if (pub_ok) {
        ESP_LOGI(TAG, "connected to agent %s:%s, publishing /%s at %d Hz",
                 CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT,
                 TOPIC_CMD_VEL, TELEOP_HZ);
        s_state = ROS_LINK_CONNECTED;
        geometry_msgs__msg__Twist msg = { 0 };
        TickType_t last = xTaskGetTickCount();
        int tick = 0, misses = 0;
        int zeros_left = 0;          /* nothing to stop at connect */
        while (wifi_up()) {
            teleop_cmd_t c;
            teleop_get(&c);
            /* Publish only while the stick is pushed, then a few zeros. */
            const bool moving = c.linear_x != 0.0f || c.angular_z != 0.0f;
            if (moving) {
                zeros_left = STOP_REPEATS;
            }
            if (moving || zeros_left > 0) {
                if (!moving) {
                    zeros_left--;
                }
                msg.linear.x = c.linear_x;
                msg.angular.z = c.angular_z;
                if (rcl_publish(&pub, &msg, NULL) == RCL_RET_OK) {
                    s_sent++;
                }
            }
            if (++tick >= TELEOP_HZ * PING_EVERY_S) {
                tick = 0;
                misses = rmw_uros_ping_agent(50, 1) == RMW_RET_OK ? 0 : misses + 1;
                if (misses >= PING_MISSES) {
                    ESP_LOGW(TAG, "agent lost");
                    break;
                }
            }
            vTaskDelayUntil(&last, pdMS_TO_TICKS(1000 / TELEOP_HZ));
        }
    } else {
        ESP_LOGW(TAG, "node/publisher init failed: %s", rcl_get_error_string().str);
        rcl_reset_error();
    }

    /* Tear down without waiting on an agent that may be gone. */
    rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
    { rmw_ret_t r_ = rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0); (void)r_; }
    if (pub_ok) {
        IGNORE_RET(rcl_publisher_fini(&pub, &node));
    }
    if (node_ok) {
        IGNORE_RET(rcl_node_fini(&node));
    }
    IGNORE_RET(rclc_support_fini(&support));
    rcl_reset_error();
}

static void link_task(void *arg)
{
    (void)arg;
    while (true) {
        if (!wifi_up()) {
            s_state = ROS_LINK_NO_WIFI;
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        s_state = ROS_LINK_SEARCHING;
        session();
        if (s_state == ROS_LINK_CONNECTED) {
            s_state = ROS_LINK_SEARCHING;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void ros_link_start(void)
{
    xTaskCreate(link_task, "ros_link", STACK_BYTES, NULL, 5, NULL);
    ESP_LOGI(TAG, "agent %s", ros_link_agent());
}

ros_link_state_t ros_link_state(void)
{
    return s_state;
}

uint32_t ros_link_sent(void)
{
    return s_sent;
}

const char *ros_link_agent(void)
{
    return CONFIG_MICRO_ROS_AGENT_IP ":" CONFIG_MICRO_ROS_AGENT_PORT;
}
