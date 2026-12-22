#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Tiny copy of the web GUI's camera picture (direction of travel: front, or
 * back while reversing). Agreed with the robot side:
 *   GET http://<agent host>:8000/commander/thumb.rgb565
 *   200: exactly 80 x 60 RGB565 little-endian, row by row, letterboxed
 *   503: no picture, or the newest is more than 5 s old
 * Plain HTTP and not ROS: a picture is far over micro-ROS's ~2 KB message
 * limit, and lost pieces would hold up the status topics.
 * One request at a time, about one a second, only while wanted.
 */
#define ROBOT_IMAGE_W 80
#define ROBOT_IMAGE_H 60

void robot_image_start(void);
/* From the UI: true while the picture is on screen. */
void robot_image_want(bool on);
/* The pixels. One buffer to save heap, so a draw may catch a half-new
 * picture; the next one repairs it. */
const uint8_t *robot_image_pixels(void);
/* False = nothing recent to show. *seq changes with every new picture. */
bool robot_image_fresh(uint32_t *seq);
