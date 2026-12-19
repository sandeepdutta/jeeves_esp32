#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * micro-ROS link to the robot: XRCE-DDS over UDP/Wi-Fi to a micro-ROS agent
 * found by discovery (multicast 239.255.0.2:7400; start the agent with
 * --discovery). If no agent answers, CONFIG_MICRO_ROS_AGENT_IP:PORT is
 * tried instead, when set. Node "jeeves_commander" publishes
 * geometry_msgs/TwistStamped on "cmd_vel" at TELEOP_HZ, best effort, only while
 * the stick is pushed; on release it sends STOP_REPEATS zero messages
 * (250 ms) and then goes quiet. The robot should still stop on its own if
 * messages stop arriving mid-drive. Reconnects by itself.
 * It also subscribes to the robot's status lights (/jeeves_diagnostics/
 * led_set, jeeves_msgs/LedSetMsg, reliable) and feeds them to robot_status.
 */

typedef enum {
    ROS_LINK_NO_WIFI,      /* waiting for Wi-Fi */
    ROS_LINK_SEARCHING,    /* pinging the agent */
    ROS_LINK_CONNECTED,    /* session up, publishing */
} ros_link_state_t;

void ros_link_start(void);
ros_link_state_t ros_link_state(void);
uint32_t ros_link_sent(void);       /* cmd_vel messages published */
/* Agent of the current / last session as "ip:port", "-" before the first. */
void ros_link_agent(char *buf, size_t len);

/* Its IP (for the voice host). False before the first connection. */
bool ros_link_agent_ip(char *ip, size_t len);
