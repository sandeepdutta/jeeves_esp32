#include "ros_link.h"

#include <geometry_msgs/msg/twist_stamped.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microros/time_sync.h>
#include <stdio.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include "esp_netif.h"
#include <string.h>
#include <uxr/client/profile/discovery/discovery.h>
#include <uxr/client/profile/transport/ip/ip.h>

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
#define DISCOVERY_TRIES 2        /* multicast 239.255.0.2:7400, agent needs --discovery */
#define DISCOVERY_MS    500
#define TIME_SYNC_MS    200      /* agent clock sync: timeout per attempt */
#define RESYNC_EVERY_S  60       /* the ESP32 clock drifts; resync once a minute */

/* Cleanup results are ignored on purpose: the agent may already be gone. */
#define IGNORE_RET(call) do { rcl_ret_t r_ = (call); (void)r_; } while (0)

typedef struct {
    char ip[40];
    char port[6];
    bool discovered;        /* false = configured fallback */
    uint32_t net, mask;     /* our Wi-Fi subnet (network order), for discovery */
} agent_addr_t;

static agent_addr_t s_agent;            /* agent of the current / last session */
static portMUX_TYPE s_agent_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile ros_link_state_t s_state = ROS_LINK_NO_WIFI;
static volatile uint32_t s_sent;

/* The agent answers once per interface it has (loopback, Docker, USB, LAN),
 * so take only an address on our own Wi-Fi subnet. */
static bool on_agent_found(const TransportLocator *loc, void *args)
{
    agent_addr_t *a = args;
    char ip[40] = "";
    uint16_t port;
    uxrIpProtocol proto;
    struct in_addr in;
    if (a->ip[0] ||
        !uxr_locator_to_ip(loc, ip, sizeof(ip), &port, &proto) || proto != UXR_IPv4 ||
        inet_pton(AF_INET, ip, &in) != 1 || (in.s_addr & a->mask) != a->net) {
        ESP_LOGD(TAG, "discovery: skipping %s", ip);
        return false;               /* keep listening */
    }
    strlcpy(a->ip, ip, sizeof(a->ip));
    snprintf(a->port, sizeof(a->port), "%u", port);
    a->discovered = true;
    return true;                    /* first agent on our subnet wins */
}

/* Discovery first; the configured address only if nobody answers.
 * False = nothing to try yet (no IP from DHCP, or no agent and no fallback). */
static bool find_agent(agent_addr_t *a)
{
    memset(a, 0, sizeof(*a));
    esp_netif_ip_info_t ipi;
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!sta || esp_netif_get_ip_info(sta, &ipi) != ESP_OK || !ipi.ip.addr) {
        return false;               /* associated but no DHCP lease yet */
    }
    a->mask = ipi.netmask.addr;
    a->net = ipi.ip.addr & ipi.netmask.addr;
    uxr_discovery_agents_default(DISCOVERY_TRIES, DISCOVERY_MS, on_agent_found, a);
    if (a->ip[0]) {
        return true;
    }
    if (CONFIG_MICRO_ROS_AGENT_IP[0]) {
        strlcpy(a->ip, CONFIG_MICRO_ROS_AGENT_IP, sizeof(a->ip));
        strlcpy(a->port, CONFIG_MICRO_ROS_AGENT_PORT, sizeof(a->port));
        a->discovered = false;
        return true;
    }
    return false;
}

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
    agent_addr_t a;
    if (!find_agent(&a)) {
        IGNORE_RET(rcl_init_options_fini(&opts));
        return;
    }
    rmw_uros_options_set_udp_address(a.ip, a.port, rmw_opts);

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
        &pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, TwistStamped),
        TOPIC_CMD_VEL) == RCL_RET_OK;

    if (pub_ok) {
        portENTER_CRITICAL(&s_agent_lock);
        s_agent = a;
        portEXIT_CRITICAL(&s_agent_lock);
        /* Stamps in the agent host's clock (the robot's), so the base can
         * age-check commands (Jazzy diff_drive_controller: cmd_vel_timeout). */
        const bool synced = rmw_uros_sync_session(TIME_SYNC_MS) == RMW_RET_OK;
        ESP_LOGI(TAG, "connected to agent %s:%s (%s), publishing /%s (TwistStamped, frame %s, "
                 "time %s) at %d Hz while moving",
                 a.ip, a.port, a.discovered ? "discovered" : "configured fallback",
                 TOPIC_CMD_VEL, CONFIG_COMMANDER_CMD_VEL_FRAME,
                 synced ? "synced to agent" : "NOT synced, stamp 0", TELEOP_HZ);
        s_state = ROS_LINK_CONNECTED;
        geometry_msgs__msg__TwistStamped msg = { 0 };
        static char frame[] = CONFIG_COMMANDER_CMD_VEL_FRAME;
        msg.header.frame_id.data = frame;
        msg.header.frame_id.size = sizeof(frame) - 1;
        msg.header.frame_id.capacity = sizeof(frame);
        TickType_t last = xTaskGetTickCount();
        int tick = 0, misses = 0, resync = 0;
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
                msg.twist.linear.x = c.linear_x;
                msg.twist.angular.z = c.angular_z;
                if (rmw_uros_epoch_synchronized()) {
                    const int64_t ns = rmw_uros_epoch_nanos();
                    msg.header.stamp.sec = (int32_t)(ns / 1000000000LL);
                    msg.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);
                }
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
                /* resync while idle, so a sync never delays a command */
                if (++resync >= RESYNC_EVERY_S && !moving && zeros_left == 0) {
                    resync = 0;
                    if (rmw_uros_sync_session(TIME_SYNC_MS) != RMW_RET_OK) {
                        ESP_LOGW(TAG, "time resync failed");
                    }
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
    ESP_LOGI(TAG, "agent: discovery%s%s", CONFIG_MICRO_ROS_AGENT_IP[0] ? ", fallback " : "",
             CONFIG_MICRO_ROS_AGENT_IP[0] ? CONFIG_MICRO_ROS_AGENT_IP ":" CONFIG_MICRO_ROS_AGENT_PORT : "");
}

ros_link_state_t ros_link_state(void)
{
    return s_state;
}

uint32_t ros_link_sent(void)
{
    return s_sent;
}

bool ros_link_agent_ip(char *ip, size_t len)
{
    portENTER_CRITICAL(&s_agent_lock);
    strlcpy(ip, s_agent.ip, len);
    portEXIT_CRITICAL(&s_agent_lock);
    return ip[0] != '\0';
}

void ros_link_agent(char *buf, size_t len)
{
    portENTER_CRITICAL(&s_agent_lock);
    agent_addr_t a = s_agent;
    portEXIT_CRITICAL(&s_agent_lock);
    if (a.ip[0]) {
        snprintf(buf, len, "%s:%s%s", a.ip, a.port, a.discovered ? "" : " (fallback)");
    } else {
        strlcpy(buf, "-", len);
    }
}
