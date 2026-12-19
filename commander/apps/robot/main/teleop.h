#pragma once

/*
 * Joystick -> cmd_vel (the Twist part of TwistStamped), sampled at TELEOP_HZ,
 * through a progressive (expo) curve: COMMANDER_STICK_EXPO.
 * Stick up = forward (+linear.x), stick right = turn right (-angular.z),
 * ROS REP 103. Inside the joystick dead zone both are exactly 0.
 * ros_link.c publishes these to the robot.
 */

#define TELEOP_HZ        20
#define TELEOP_MAX_LIN   0.25f    /* m/s at full stick */
#define TELEOP_MAX_ANG   0.375f    /* rad/s at full stick */

typedef struct {
    float linear_x;     /* m/s */
    float angular_z;    /* rad/s */
    unsigned seq;       /* increments every sample */
} teleop_cmd_t;

void teleop_start(void);
void teleop_get(teleop_cmd_t *cmd);
