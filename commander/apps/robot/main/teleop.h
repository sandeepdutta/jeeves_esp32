#pragma once

/*
 * Joystick -> cmd_vel (geometry_msgs/Twist subset), sampled at TELEOP_HZ.
 * Stick up = forward (+linear.x), stick right = turn right (-angular.z),
 * ROS REP 103. Inside the joystick dead zone both are exactly 0.
 * Transport to the robot is not decided yet: this only computes the values.
 */

#define TELEOP_HZ        20
#define TELEOP_MAX_LIN   0.50f    /* m/s at full stick */
#define TELEOP_MAX_ANG   1.50f    /* rad/s at full stick */

typedef struct {
    float linear_x;     /* m/s */
    float angular_z;    /* rad/s */
    unsigned seq;       /* increments every sample */
} teleop_cmd_t;

void teleop_start(void);
void teleop_get(teleop_cmd_t *cmd);
