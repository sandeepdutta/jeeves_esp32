#pragma once

#include <stdint.h>

/*
 * micro-ROS link to the robot: XRCE-DDS over UDP/Wi-Fi to a micro-ROS agent
 * (CONFIG_MICRO_ROS_AGENT_IP:PORT). Node "jeeves_commander" publishes
 * geometry_msgs/Twist on "cmd_vel" at TELEOP_HZ, best effort, only while
 * the stick is pushed; on release it sends STOP_REPEATS zero messages
 * (250 ms) and then goes quiet. The robot should still stop on its own if
 * messages stop arriving mid-drive. Reconnects by itself.
 */

typedef enum {
    ROS_LINK_NO_WIFI,      /* waiting for Wi-Fi */
    ROS_LINK_SEARCHING,    /* pinging the agent */
    ROS_LINK_CONNECTED,    /* session up, publishing */
} ros_link_state_t;

void ros_link_start(void);
ros_link_state_t ros_link_state(void);
uint32_t ros_link_sent(void);       /* cmd_vel messages published */
const char *ros_link_agent(void);   /* "ip:port" */
