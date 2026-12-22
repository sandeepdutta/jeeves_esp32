#include "robot_image.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ros_link.h"
#include "voice.h"

static const char *TAG = "image";

#define PORT        8000
#define PATH        "/commander/thumb.rgb565"
#define BYTES       (ROBOT_IMAGE_W * ROBOT_IMAGE_H * 2)
#define PERIOD_MS   1000     /* between pictures */
#define RETRY_MS    3000     /* after a failure */
#define TIMEOUT_MS  2000     /* connect, and each wait for data */
#define TOTAL_MS    4000     /* whole request */
#define STALE_MS    5000     /* older than this is not shown */

/* Word-aligned for the LVGL blitter. */
static uint8_t s_px[BYTES] __attribute__((aligned(4)));
static volatile bool s_want, s_have;
static volatile uint32_t s_seq, s_ok_ms;

typedef enum { GOT_IMAGE, NO_IMAGE, FAILED } result_t;

static int connect_robot(void)
{
    char ip[40];
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(PORT) };
    if (!ros_link_agent_ip(ip, sizeof(ip)) || inet_pton(AF_INET, ip, &a.sin_addr) != 1) {
        return -1;
    }
    int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s < 0) {
        return -1;
    }
    const int fl = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, fl | O_NONBLOCK);
    int r = connect(s, (struct sockaddr *)&a, sizeof(a));
    if (r < 0 && errno == EINPROGRESS) {
        fd_set w;
        FD_ZERO(&w);
        FD_SET(s, &w);
        struct timeval tv = { .tv_sec = TIMEOUT_MS / 1000 };
        if (select(s + 1, NULL, &w, NULL, &tv) == 1) {
            int err = 0;
            socklen_t len = sizeof(err);
            getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &len);
            r = err ? -1 : 0;
        }
    }
    if (r < 0) {
        close(s);
        return -1;
    }
    fcntl(s, F_SETFL, fl);
    const struct timeval tv = { .tv_sec = TIMEOUT_MS / 1000 };
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    return s;
}

/* One header line without its CR LF, cut to fit. False = connection gone. */
static bool read_line(int s, char *out, size_t len, uint32_t t0)
{
    size_t n = 0;
    char c;
    while (esp_log_timestamp() - t0 < TOTAL_MS && recv(s, &c, 1, 0) == 1) {
        if (c == '\n') {
            out[n] = '\0';
            return true;
        }
        if (c != '\r' && n < len - 1) {
            out[n++] = c;
        }
    }
    return false;
}

static result_t request(int s)
{
    static const char REQ[] = "GET " PATH " HTTP/1.0\r\n\r\n";
    const uint32_t t0 = esp_log_timestamp();
    if (send(s, REQ, sizeof(REQ) - 1, 0) != (int)sizeof(REQ) - 1) {
        return FAILED;
    }
    char line[64];
    int status = 0, length = -1;
    if (!read_line(s, line, sizeof(line), t0) || sscanf(line, "HTTP/%*s %d", &status) != 1) {
        return FAILED;
    }
    do {
        if (!read_line(s, line, sizeof(line), t0)) {
            return FAILED;
        }
        if (strncasecmp(line, "Content-Length:", 15) == 0) {
            length = atoi(line + 15);
        }
    } while (line[0]);
    if (status == 503) {
        return NO_IMAGE;
    }
    if (status != 200 || length != BYTES) {
        ESP_LOGD(TAG, "unexpected answer: status %d, %d bytes", status, length);
        return FAILED;
    }
    int got = 0;
    while (got < BYTES) {
        const int n = esp_log_timestamp() - t0 < TOTAL_MS ? recv(s, s_px + got, BYTES - got, 0) : 0;
        if (n <= 0) {
            return FAILED;
        }
        got += n;
    }
    /* Let the robot close first: the side that closes first keeps the dead
     * connection in memory for a while, and we do this every second. */
    char c;
    (void)!recv(s, &c, 1, 0);
    return GOT_IMAGE;
}

/* Not while a voice command is running: it needs the heap and the link. */
static bool wanted(void)
{
    voice_status_t v;
    voice_get(&v);
    return s_want && ros_link_state() == ROS_LINK_CONNECTED &&
           v.state != VOICE_LISTENING && v.state != VOICE_THINKING;
}

static void image_task(void *arg)
{
    (void)arg;
    result_t last = GOT_IMAGE;
    bool first = true;
    while (true) {
        if (!wanted()) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        const int s = connect_robot();
        const result_t r = s < 0 ? FAILED : request(s);
        if (s >= 0) {
            close(s);
        }
        if (r == GOT_IMAGE) {
            s_ok_ms = esp_log_timestamp();
            s_seq++;
            s_have = true;
        } else if (r == NO_IMAGE) {
            s_have = false;
        }                                   /* a failure: keep the last until it is stale */
        if (first || r != last) {
            ESP_LOGI(TAG, "%s", r == GOT_IMAGE ? "camera picture arriving"
                              : r == NO_IMAGE  ? "robot has no camera picture"
                                               : "no answer from the robot's web server");
            first = false;
            last = r;
        }
        vTaskDelay(pdMS_TO_TICKS(r == GOT_IMAGE ? PERIOD_MS : RETRY_MS));
    }
}

void robot_image_start(void)
{
    xTaskCreate(image_task, "image", 3072, NULL, 3, NULL);
}

void robot_image_want(bool on)
{
    s_want = on;
}

const uint8_t *robot_image_pixels(void)
{
    return s_px;
}

bool robot_image_fresh(uint32_t *seq)
{
    *seq = s_seq;
    return s_have && esp_log_timestamp() - s_ok_ms < STALE_MS;
}
