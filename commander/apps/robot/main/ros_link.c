#include "ros_link.h"

#include <geometry_msgs/msg/twist_stamped.h>
#include <jeeves_msgs/msg/led_set_msg.h>
#include <std_msgs/msg/string.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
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
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "robot_locations.h"
#include "robot_status.h"
#include "teleop.h"
#include "wifi.h"

static const char *TAG = "ros_link";

#define NODE_NAME       "jeeves_commander"
#define TOPIC_CMD_VEL   "cmd_vel"
/* The robot's status lights (web GUI), from its jeeves_diagnostics node:
 * reliable, one message per light on change, all 8 when we subscribe. */
#define TOPIC_LEDS      "/jeeves_diagnostics/led_set"
/* Locations, agreed with the robot's jeeves_gui web_server (std_msgs/String):
 * the list and the GUI status line come on change and every 2 s; commands
 * are "go <name>" / "cancel", run exactly like the web GUI's buttons. */
#define TOPIC_LOCATIONS "/jeeves_gui/locations"
#define TOPIC_GUI_STAT  "/jeeves_gui/status"
#define TOPIC_SNAPSHOT  "/jeeves_gui/snapshot"   /* snapshot results, see robot_locations.h */
#define TOPIC_GUI_CMD   "/jeeves_gui/command"
#define DRAIN_MAX       12       /* messages taken per 50 ms tick at most */
#define STOP_REPEATS    5        /* zeros sent after release (250 ms): a lost one can't leave the robot moving */
#define PING_EVERY_S    1        /* agent liveness check while connected */
#define PING_TIMEOUT_MS 200      /* per check: both ends sit near -70 dBm, replies can be late */
#define PING_MISSES     5        /* consecutive misses = link lost (~6 s of silence) */
#define PROBE_LOG_EVERY 10       /* log every Nth failed pre-connect probe */
#define STACK_BYTES     6144     /* measured: ~3 kB used incl. connect */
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

/* Incoming messages. Strings get fixed buffers: micro-ROS has no heap
 * allocation for them. Every callback counts, so the loop can drain. */
static jeeves_msgs__msg__LedSetMsg s_led_msg;   /* no strings */
static char s_list_buf[512], s_stat_buf[ROBOT_LOC_STATUS], s_snap_buf[ROBOT_LOC_SNAP];
static std_msgs__msg__String s_list_msg = { .data = { s_list_buf, 0, sizeof(s_list_buf) } };
static std_msgs__msg__String s_stat_msg = { .data = { s_stat_buf, 0, sizeof(s_stat_buf) } };
static std_msgs__msg__String s_snap_msg = { .data = { s_snap_buf, 0, sizeof(s_snap_buf) } };
static uint32_t s_taken;

static void on_led(const void *m)
{
    const jeeves_msgs__msg__LedSetMsg *l = m;
    robot_status_led(l->led_cmd, l->led_number, l->red, l->green, l->blue);
    s_taken++;
}

static void on_locations(const void *m)
{
    const std_msgs__msg__String *t = m;
    robot_locations_set_list(t->data.data, (int)t->data.size);
    s_taken++;
}

static void on_gui_status(const void *m)
{
    const std_msgs__msg__String *t = m;
    robot_locations_set_status(t->data.data, (int)t->data.size);
    s_taken++;
}

static void on_snapshot(const void *m)
{
    const std_msgs__msg__String *t = m;
    robot_locations_set_snapshot(t->data.data, (int)t->data.size);
    s_taken++;
}

/* Optional subscriptions: cmd_vel works without any of them. */
typedef struct {
    const char *topic, *what;
    const rosidl_message_type_support_t *type;
    void *msg;
    rclc_subscription_callback_t cb;
    rcl_subscription_t sub;
    bool ok;
} sub_t;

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

    /* Fixed client key from the MAC: on reconnect the agent replaces our old
     * session instead of keeping it (and a stale /jeeves_commander node). */
    {
        uint8_t mac[6] = { 0 };
        esp_read_mac(mac, ESP_MAC_WIFI_STA);
        uint32_t key = ((uint32_t)mac[2] << 24) | ((uint32_t)mac[3] << 16) |
                       ((uint32_t)mac[4] << 8) | mac[5];
        rmw_uros_options_set_client_key(key ? key : 1, rmw_opts);
    }

    /* Cheap probe first, so a missing agent doesn't cost a full init. */
    static unsigned probe_fails;
    if (rmw_uros_ping_agent_options(PING_TIMEOUT_MS, 2, rmw_opts) != RMW_RET_OK) {
        if (probe_fails++ % PROBE_LOG_EVERY == 0) {
            wifi_status_t ws;
            wifi_get_status(&ws);
            ESP_LOGW(TAG, "no reply from agent %s:%s (%u tries, RSSI %d dBm)",
                     a.ip, a.port, probe_fails, ws.rssi);
        }
        IGNORE_RET(rcl_init_options_fini(&opts));
        return;
    }
    probe_fails = 0;

    rclc_support_t support;
    /* Clean slate. With our fixed client key, the agent reuses a session it
     * still holds for us (reset, sleep or a lost link never closed it):
     * old node, subscriptions and all, so our fresh creates fail. Open once
     * and close at once: the close (DELETE_CLIENT) makes the agent drop
     * everything. The real session below then starts empty. */
    if (rclc_support_init_with_options(&support, 0, NULL, &opts, &alloc) == RCL_RET_OK) {
        IGNORE_RET(rclc_support_fini(&support));
    } else {
        rcl_reset_error();
    }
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

    /* Optional extras: status lights, locations, GUI status, snapshot results. All reliable. */
    sub_t subs[] = {
        { .topic = TOPIC_LEDS, .what = "status lights", .msg = &s_led_msg, .cb = on_led,
          .type = ROSIDL_GET_MSG_TYPE_SUPPORT(jeeves_msgs, msg, LedSetMsg) },
        { .topic = TOPIC_LOCATIONS, .what = "locations", .msg = &s_list_msg, .cb = on_locations,
          .type = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String) },
        { .topic = TOPIC_GUI_STAT, .what = "GUI status", .msg = &s_stat_msg, .cb = on_gui_status,
          .type = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String) },
        /* 4th and last subscription slot (app-colcon.meta: max 4) */
        { .topic = TOPIC_SNAPSHOT, .what = "snapshot results", .msg = &s_snap_msg, .cb = on_snapshot,
          .type = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String) },
    };
    const int nsubs = (int)(sizeof(subs) / sizeof(subs[0]));
    rclc_executor_t exec = rclc_executor_get_zero_initialized_executor();
    const bool exec_init = pub_ok &&
        rclc_executor_init(&exec, &support.context, (size_t)nsubs, &alloc) == RCL_RET_OK;
    int nsub_ok = 0;
    for (int i = 0; i < nsubs; i++) {
        subs[i].sub = rcl_get_zero_initialized_subscription();
        subs[i].ok = exec_init &&
            rclc_subscription_init_default(&subs[i].sub, &node, subs[i].type, subs[i].topic) == RCL_RET_OK;
        if (subs[i].ok && rclc_executor_add_subscription(&exec, &subs[i].sub, subs[i].msg,
                                                         subs[i].cb, ON_NEW_DATA) != RCL_RET_OK) {
            IGNORE_RET(rcl_subscription_fini(&subs[i].sub, &node));
            subs[i].ok = false;
        }
        if (subs[i].ok) {
            nsub_ok++;
        } else if (pub_ok) {
            ESP_LOGW(TAG, "no %s: subscribing to %s failed: %s", subs[i].what, subs[i].topic,
                     rcl_get_error_string().str);
            rcl_reset_error();
        }
    }
    rcl_publisher_t cmd_pub = rcl_get_zero_initialized_publisher();
    const bool cmd_ok = pub_ok && rclc_publisher_init_default(
        &cmd_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
        TOPIC_GUI_CMD) == RCL_RET_OK;
    if (pub_ok && !cmd_ok) {
        ESP_LOGW(TAG, "no location commands: %s failed: %s", TOPIC_GUI_CMD,
                 rcl_get_error_string().str);
        rcl_reset_error();
    }
    robot_status_reset();
    robot_locations_clear();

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
        for (int i = 0; i < nsubs; i++) {
            if (subs[i].ok) {
                ESP_LOGI(TAG, "subscribed to %s (%s)", subs[i].topic, subs[i].what);
            }
        }
        if (cmd_ok) {
            ESP_LOGI(TAG, "location commands on %s", TOPIC_GUI_CMD);
        }
        s_state = ROS_LINK_CONNECTED;
        geometry_msgs__msg__TwistStamped msg = { 0 };
        static char frame[] = CONFIG_COMMANDER_CMD_VEL_FRAME;
        msg.header.frame_id.data = frame;
        msg.header.frame_id.size = sizeof(frame) - 1;
        msg.header.frame_id.capacity = sizeof(frame);
        TickType_t last = xTaskGetTickCount();
        int tick = 0, misses = 0, resync = 0;
        int zeros_left = 0;          /* nothing to stop at connect */
        unsigned drive_ok = 0, drive_fail = 0;   /* per stick push, for the log */
        while (wifi_up()) {
            teleop_cmd_t c;
            teleop_get(&c);
            /* Publish only while the stick is pushed, then a few zeros. */
            const bool moving = c.linear_x != 0.0f || c.angular_z != 0.0f;
            if (moving) {
                zeros_left = STOP_REPEATS;
            }
            if (moving || zeros_left > 0) {
                if (moving && drive_ok + drive_fail == 0) {
                    ESP_LOGI(TAG, "%s: driving (%.2f m/s, %.2f rad/s)", TOPIC_CMD_VEL,
                             c.linear_x, c.angular_z);
                }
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
                    drive_ok++;
                } else {
                    drive_fail++;
                }
                if (zeros_left == 0) {
                    ESP_LOGI(TAG, "%s: stopped, sent %u%s", TOPIC_CMD_VEL, drive_ok,
                             drive_fail ? " (some FAILED)" : "");
                    if (drive_fail) {
                        ESP_LOGW(TAG, "%s: %u publishes failed", TOPIC_CMD_VEL, drive_fail);
                    }
                    drive_ok = drive_fail = 0;
                }
            }
            /* Take everything waiting (the robot sends all 8 lights at
             * once when we subscribe). */
            for (int k = 0; nsub_ok > 0 && k < DRAIN_MAX; k++) {
                const uint32_t before = s_taken;
                IGNORE_RET(rclc_executor_spin_some(&exec, 0));
                if (s_taken == before) {
                    break;
                }
            }
            /* A Locations page press: "go <name>" or "cancel". */
            char cmd[ROBOT_LOC_CMD];
            if (robot_locations_take_command(cmd, sizeof(cmd))) {
                if (cmd_ok) {
                    std_msgs__msg__String out = { .data = { cmd, strlen(cmd), sizeof(cmd) } };
                    const bool sent = rcl_publish(&cmd_pub, &out, NULL) == RCL_RET_OK;
                    ESP_LOGI(TAG, "%s: \"%s\"%s", TOPIC_GUI_CMD, cmd, sent ? "" : " FAILED");
                } else {
                    ESP_LOGW(TAG, "dropped \"%s\": no %s publisher", cmd, TOPIC_GUI_CMD);
                }
            }
            if (++tick >= TELEOP_HZ * PING_EVERY_S) {
                tick = 0;
                misses = rmw_uros_ping_agent(PING_TIMEOUT_MS, 1) == RMW_RET_OK ? 0 : misses + 1;
                if (misses > 0) {
                    ESP_LOGW(TAG, "agent ping missed (%d of %d)", misses, PING_MISSES);
                }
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
    robot_status_reset();
    robot_locations_clear();
    if (exec_init) {
        IGNORE_RET(rclc_executor_fini(&exec));
    }
    for (int i = 0; i < nsubs; i++) {
        if (subs[i].ok) {
            IGNORE_RET(rcl_subscription_fini(&subs[i].sub, &node));
        }
    }
    if (cmd_ok) {
        IGNORE_RET(rcl_publisher_fini(&cmd_pub, &node));
    }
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
