#include "voice.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>

#include "audio.h"
#include "buttons.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "mic.h"
#include "ros_link.h"
#include "wifi.h"

static const char *TAG = "voice";

/* Protocol v1, tcp_voice_protocol.md */
#define FT_START        0x01
#define FT_AUDIO        0x02
#define FT_END          0x03
#define FT_RESULT       0x82
#define FRAME_MAX       4096
#define END_RELEASED    0
#define END_LIMIT       1
#define END_CANCELLED   2
#define DEVICE_NAME     "commander"

#define PTT_BUTTON      1                       /* button 2 (top) */
#define POLL_MS         20
#define CONNECT_MS      2000
#define MIN_PRESS_MS    300                     /* shorter = mis-press */
#define MAX_AUDIO_MS    30000
#define RESULT_WAIT_S   15
#define SHOW_MS         6000                    /* result / error on screen */
#define BYTES_PER_MS    (MIC_SAMPLE_RATE * 2 / 1000)
#define PREBUF_BYTES    (MIC_SAMPLE_RATE * 2)   /* 1 s while connecting */
#define CHUNK_BYTES     1024                    /* 32 ms per AUDIO frame */

static voice_status_t s_st;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static StreamBufferHandle_t s_sb;
static uint8_t s_frame[3 + FRAME_MAX];

static void set_state(voice_state_t state, const char *reply)
{
    portENTER_CRITICAL(&s_lock);
    s_st.state = state;
    if (reply) {
        strlcpy(s_st.reply, reply, sizeof(s_st.reply));
        s_st.heard[0] = '\0';
    }
    portEXIT_CRITICAL(&s_lock);
}

static bool ptt_down(void)
{
    button_state_t b;
    buttons_get(PTT_BUTTON, &b);
    return b.pressed;
}

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

/* The voice bridge runs on the robot, so by default it is the micro-ROS
 * agent's host: the discovered one, else the configured agent IP.
 * CONFIG_COMMANDER_VOICE_HOST overrides both. "" = not known yet. */
static const char *host(void)
{
    static char ip[40];
    if (CONFIG_COMMANDER_VOICE_HOST[0]) {
        return CONFIG_COMMANDER_VOICE_HOST;
    }
    if (!ros_link_agent_ip(ip, sizeof(ip))) {
        strlcpy(ip, CONFIG_MICRO_ROS_AGENT_IP, sizeof(ip));
    }
    return ip;
}

/* ---------------------------------------------------------------- socket */

/* Non-blocking connect, polled so a release during the connect is seen.
 * *released_at is set (ms) if the button comes up meanwhile. */
static int connect_robot(int64_t *released_at)
{
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(CONFIG_COMMANDER_VOICE_PORT) };
    if (inet_pton(AF_INET, host(), &a.sin_addr) != 1) {
        return -1;
    }
    int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s < 0) {
        return -1;
    }
    const int fl = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, fl | O_NONBLOCK);
    int r = connect(s, (struct sockaddr *)&a, sizeof(a));
    const int64_t t0 = now_ms();
    while (r < 0 && errno == EINPROGRESS && now_ms() - t0 < CONNECT_MS) {
        fd_set w;
        FD_ZERO(&w);
        FD_SET(s, &w);
        struct timeval tv = { .tv_usec = POLL_MS * 1000 };
        if (select(s + 1, NULL, &w, NULL, &tv) == 1) {
            int err = 0;
            socklen_t len = sizeof(err);
            getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &len);
            r = err ? -1 : 0;
            break;
        }
        if (!*released_at && !ptt_down()) {
            *released_at = now_ms();
        }
    }
    if (r < 0) {
        close(s);
        return -1;
    }
    fcntl(s, F_SETFL, fl);
    const int one = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    const struct timeval snd = { .tv_sec = 2 };
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &snd, sizeof(snd));
    const struct timeval rcv = { .tv_sec = RESULT_WAIT_S };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &rcv, sizeof(rcv));
    return s;
}

static bool send_all(int s, const void *buf, size_t len)
{
    const uint8_t *p = buf;
    while (len) {
        int n = send(s, p, len, 0);
        if (n <= 0) {
            return false;
        }
        p += n;
        len -= n;
    }
    return true;
}

static bool send_frame(int s, uint8_t type, const void *payload, uint16_t len)
{
    s_frame[0] = type;
    s_frame[1] = len & 0xff;
    s_frame[2] = len >> 8;
    if (len) {
        memcpy(&s_frame[3], payload, len);
    }
    return send_all(s, s_frame, 3 + len);
}

static bool recv_all(int s, void *buf, size_t len)
{
    uint8_t *p = buf;
    while (len) {
        int n = recv(s, p, len, 0);
        if (n <= 0) {
            return false;
        }
        p += n;
        len -= n;
    }
    return true;
}

static uint16_t le16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

/* Copy a length-prefixed string out of a RESULT payload. */
static bool take_str(const uint8_t **p, const uint8_t *end, char *out, size_t out_len)
{
    if (end - *p < 2) {
        return false;
    }
    uint16_t n = le16(*p);
    *p += 2;
    if (end - *p < n) {
        return false;
    }
    size_t c = n < out_len - 1 ? n : out_len - 1;
    memcpy(out, *p, c);
    out[c] = '\0';
    *p += n;
    return true;
}

/* Wait for RESULT (skipping unknown frames). False on timeout / bad data. */
static bool read_result(int s)
{
    uint8_t hdr[3];
    while (recv_all(s, hdr, 3)) {
        uint16_t len = le16(&hdr[1]);
        if (len > FRAME_MAX || !recv_all(s, s_frame, len)) {
            return false;
        }
        if (hdr[0] != FT_RESULT) {
            continue;                       /* future frame types: skip */
        }
        if (len < 1) {
            return false;
        }
        const uint8_t *p = s_frame + 1, *end = s_frame + len;
        voice_status_t r = { .state = VOICE_RESULT, .status = s_frame[0] };
        if (!take_str(&p, end, r.heard, sizeof(r.heard)) ||
            !take_str(&p, end, r.reply, sizeof(r.reply))) {
            return false;
        }
        portENTER_CRITICAL(&s_lock);
        r.ms = s_st.ms;
        s_st = r;
        portEXIT_CRITICAL(&s_lock);
        ESP_LOGI(TAG, "RESULT %u: heard \"%s\", reply \"%s\"", r.status, r.heard, r.reply);
        if (r.status == 0) {
            audio_play_cue(AUDIO_CUE_HEARD);    /* recognised as a command */
        } else if (r.status == 1 || r.status == 2) {
            audio_play_cue(AUDIO_CUE_PARDON);   /* not a command / no speech */
        }
        return true;
    }
    return false;
}

/* ------------------------------------------------------------- utterance */

/* One press. Returns true if something should stay on screen. */
static bool utterance(void)
{
    const int64_t pressed_at = now_ms();
    int64_t released_at = 0;

    mic_status_t m;
    mic_get_status(&m);
    wifi_status_t w;
    wifi_get_status(&w);
    if (!m.ok || !w.connected) {
        set_state(VOICE_ERROR, !w.connected ? "No Wi-Fi" : "Mic: no signal");
        return true;
    }

    /* Capture from the press, while connecting: no lost first word. */
    xStreamBufferReset(s_sb);
    mic_stream_start(s_sb);
    portENTER_CRITICAL(&s_lock);
    s_st.ms = 0;
    portEXIT_CRITICAL(&s_lock);
    set_state(VOICE_LISTENING, "");

    int s = connect_robot(&released_at);
    if (!released_at && !ptt_down()) {
        released_at = now_ms();
    }
    const bool short_press = released_at && released_at - pressed_at < MIN_PRESS_MS;
    if (s < 0 || short_press) {
        mic_stream_stop();
        if (s >= 0) {
            close(s);                       /* cancelled before START: just close */
        }
        if (short_press) {
            set_state(VOICE_IDLE, "");
            return false;
        }
        const char *h = host();
        ESP_LOGW(TAG, "robot %s:%d not reachable", h[0] ? h : "(not found yet)",
                 CONFIG_COMMANDER_VOICE_PORT);
        set_state(VOICE_ERROR, h[0] ? "Robot not reachable" : "Robot not found yet");
        audio_play_tone(300, 150);
        return true;
    }

    /* START: magic, version 1, format 1 (s16le), 1 channel, reserved, rate, name */
    uint8_t start[12 + sizeof(DEVICE_NAME) - 1] = { 'J', 'V', 'O', 'X', 1, 1, 1, 0 };
    const uint32_t rate = MIC_SAMPLE_RATE;
    memcpy(&start[8], &rate, 4);
    memcpy(&start[12], DEVICE_NAME, sizeof(DEVICE_NAME) - 1);
    bool ok = send_frame(s, FT_START, start, sizeof(start));

    uint32_t sent = 0;
    uint8_t reason = END_RELEASED;
    bool capturing = true;
    while (ok) {
        if (capturing) {
            if (!released_at && !ptt_down()) {
                released_at = now_ms();
            }
            if (released_at && released_at - pressed_at < MIN_PRESS_MS) {
                reason = END_CANCELLED;
                capturing = false;
            } else if (released_at) {
                capturing = false;
            } else if (sent >= MAX_AUDIO_MS * BYTES_PER_MS) {
                reason = END_LIMIT;
                capturing = false;
            }
            if (!capturing) {
                mic_stream_stop();
                if (reason == END_CANCELLED) {
                    break;                  /* don't send the rest */
                }
            }
        }
        size_t room = MAX_AUDIO_MS * BYTES_PER_MS - sent;
        size_t want = room < CHUNK_BYTES ? room : CHUNK_BYTES;
        size_t n = want ? xStreamBufferReceive(s_sb, &s_frame[3], want, pdMS_TO_TICKS(40)) : 0;
        n &= ~(size_t)1;                    /* whole samples, never empty */
        if (n) {
            /* payload already in s_frame[3..]: just fill in the header */
            s_frame[0] = FT_AUDIO;
            s_frame[1] = n & 0xff;
            s_frame[2] = n >> 8;
            ok = send_all(s, s_frame, 3 + n);
            sent += n;
            portENTER_CRITICAL(&s_lock);
            s_st.ms = sent / BYTES_PER_MS;
            portEXIT_CRITICAL(&s_lock);
        } else if (!capturing) {
            break;                          /* stopped and drained */
        }
    }
    mic_stream_stop();
    if (ok) {
        ok = send_frame(s, FT_END, &reason, 1);
    }
    ESP_LOGI(TAG, "utterance: %" PRIu32 " ms, END(%u), %s, %" PRIu32 " bytes dropped",
             sent / BYTES_PER_MS, reason, ok ? "sent" : "send failed", mic_stream_dropped());

    if (reason == END_CANCELLED) {
        close(s);
        set_state(VOICE_IDLE, "");
        return false;
    }
    if (!ok) {
        close(s);
        set_state(VOICE_ERROR, "Connection lost");
        return true;
    }
    audio_play_tone(900, 60);               /* "got it" */
    set_state(VOICE_THINKING, NULL);
    bool got = read_result(s);
    close(s);
    if (!got) {
        set_state(VOICE_ERROR, "No answer from robot");
    }
    return true;
}

static void voice_task(void *arg)
{
    (void)arg;
    bool armed = false;         /* button 2 may be down from power-on */
    int64_t shown_at = 0;
    while (true) {
        const bool down = ptt_down();
        if (!down) {
            armed = true;
        } else if (armed) {
            armed = false;      /* one utterance per press */
            if (utterance()) {
                shown_at = now_ms();
            }
        }
        voice_status_t st;
        voice_get(&st);
        if ((st.state == VOICE_RESULT || st.state == VOICE_ERROR) &&
            now_ms() - shown_at > SHOW_MS) {
            set_state(VOICE_IDLE, "");
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

void voice_start(void)
{
    s_sb = xStreamBufferCreate(PREBUF_BYTES, 1);
    if (!s_sb) {
        ESP_LOGE(TAG, "no memory for the voice buffer");
        return;
    }
    xTaskCreate(voice_task, "voice", 4096, NULL, 6, NULL);
    ESP_LOGI(TAG, "push-to-talk on button 2, robot %s:%d (protocol v1)",
             CONFIG_COMMANDER_VOICE_HOST[0] ? CONFIG_COMMANDER_VOICE_HOST : "<micro-ROS agent host>",
             CONFIG_COMMANDER_VOICE_PORT);
}

void voice_get(voice_status_t *st)
{
    portENTER_CRITICAL(&s_lock);
    *st = s_st;
    portEXIT_CRITICAL(&s_lock);
}
