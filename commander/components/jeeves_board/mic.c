#include "mic.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "audio.h"
#include "board.h"

#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "mic";

#define FRAMES      256                 /* stereo frames per read, 16 ms; also sizes the
                                         * DMA queue (6 x FRAMES / 2 = 48 ms of slack) */
#define FULL_SCALE  8388608.0f          /* 2^23: INMP441 is 24-bit */
#define DB_FLOOR    -120.0f
#define LOG_EVERY_MS 1000

static i2s_chan_handle_t s_rx;
static int32_t s_frames[FRAMES * 2];
static float s_hp[FRAMES][2];           /* high-passed samples of the last read */
static mic_status_t s_st;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static int16_t *s_rec;                  /* MIC_REC_RATE, 16-bit */
static volatile size_t s_rec_len, s_rec_target;
static volatile bool s_recording;
static volatile bool s_hpf_on = true;
static int s_rec_clips;
static volatile int s_rx_ovf;           /* I2S RX queue overflows (ISR) */
static int s_rec_ovf0, s_rec_skipped, s_rec_jumps;
static int16_t s_rec_prev;

static StreamBufferHandle_t volatile s_stream;
static volatile uint32_t s_stream_dropped;
static int16_t s_stream_buf[FRAMES];

static bool IRAM_ATTR on_rx_ovf(i2s_chan_handle_t h, i2s_event_data_t *e, void *ctx)
{
    s_rx_ovf++;
    return false;
}

/* 2nd-order Butterworth high-pass (RBJ biquad), direct form I. */
typedef struct {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
} biquad_t;

static void hpf_init(biquad_t *f, float fc, float fs)
{
    const float w0 = 2.0f * (float)M_PI * fc / fs;
    const float alpha = sinf(w0) / (2.0f * 0.70710678f);
    const float c = cosf(w0);
    const float a0 = 1.0f + alpha;
    f->b0 = (1.0f + c) / 2.0f / a0;
    f->b1 = -(1.0f + c) / a0;
    f->b2 = (1.0f + c) / 2.0f / a0;
    f->a1 = -2.0f * c / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->x1 = f->x2 = f->y1 = f->y2 = 0;
}

static inline float biquad(biquad_t *f, float x)
{
    float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

/* RBJ low-pass biquad with quality factor q. */
static void lpf_init(biquad_t *f, float fc, float fs, float q)
{
    const float w0 = 2.0f * (float)M_PI * fc / fs;
    const float alpha = sinf(w0) / (2.0f * q);
    const float c = cosf(w0);
    const float a0 = 1.0f + alpha;
    f->b0 = (1.0f - c) / 2.0f / a0;
    f->b1 = (1.0f - c) / a0;
    f->b2 = (1.0f - c) / 2.0f / a0;
    f->a1 = -2.0f * c / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->x1 = f->x2 = f->y1 = f->y2 = 0;
}

static float to_db(float v)
{
    if (v <= 0) {
        return DB_FLOOR;
    }
    float db = 20.0f * log10f(v / FULL_SCALE);
    return db < DB_FLOOR ? DB_FLOOR : db;
}

static void mic_task(void *arg)
{
    (void)arg;
    float dc[2] = { 0, 0 };
    biquad_t hpf[2];
    hpf_init(&hpf[0], MIC_HPF_HZ, MIC_SAMPLE_RATE);
    hpf_init(&hpf[1], MIC_HPF_HZ, MIC_SAMPLE_RATE);
    int64_t last_log = 0;
    /* 4th-order Butterworth low-pass at 3.4 kHz (two biquads) before
     * dropping every other sample: keeps 4-8 kHz from aliasing down. */
    biquad_t aa[2];
    lpf_init(&aa[0], MIC_REC_LPF_HZ, MIC_SAMPLE_RATE, 0.54119610f);
    lpf_init(&aa[1], MIC_REC_LPF_HZ, MIC_SAMPLE_RATE, 1.30656296f);
    int decim_n = 0;

    while (true) {
        size_t got = 0;
        if (i2s_channel_read(s_rx, s_frames, sizeof(s_frames), &got, pdMS_TO_TICKS(200)) != ESP_OK) {
            continue;
        }
        const size_t n = got / (2 * sizeof(int32_t));
        if (n == 0) {
            continue;
        }

        float sumsq[2] = { 0, 0 }, peak[2] = { 0, 0 };
        float sumsq_hp[2] = { 0, 0 }, peak_hp[2] = { 0, 0 };
        for (size_t i = 0; i < n; i++) {
            for (int c = 0; c < 2; c++) {
                const float x = (float)(s_frames[2 * i + c] >> 8);   /* 24-bit, MSB-aligned */
                dc[c] += (x - dc[c]) * 0.001f;                 /* remove DC offset only */
                const float v = x - dc[c];
                sumsq[c] += v * v;
                if (fabsf(v) > peak[c]) {
                    peak[c] = fabsf(v);
                }
                const float h = biquad(&hpf[c], v);
                s_hp[i][c] = h;
                sumsq_hp[c] += h * h;
                if (fabsf(h) > peak_hp[c]) {
                    peak_hp[c] = fabsf(h);
                }
            }
        }

        mic_status_t st;
        portENTER_CRITICAL(&s_lock);
        st = s_st;
        portEXIT_CRITICAL(&s_lock);

        for (int c = 0; c < 2; c++) {
            st.rms_db[c] = to_db(sqrtf(sumsq[c] / n));
            st.peak_db[c] = to_db(peak[c]);
            st.rms_hp_db[c] = to_db(sqrtf(sumsq_hp[c] / n));
            st.peak_hp_db[c] = to_db(peak_hp[c]);
            st.raw[c] = s_frames[2 * (n - 1) + c];
        }
        /* A slot with no mic reads constant 0 (or -1): its RMS is ~0. */
        int best = st.rms_db[1] > st.rms_db[0] ? 1 : 0;
        st.ok = st.rms_db[best] > -110.0f;
        st.channel = st.ok ? best : -1;

        /* Recording: active slot, (high-passed), low-passed, 16 -> 8 kHz. */
        if (s_recording && !st.ok) {
            s_rec_skipped++;
        }
        if (s_recording && st.ok) {
            const int c = st.channel;
            for (size_t i = 0; i < n && s_rec_len < s_rec_target; i++) {
                float x = s_hpf_on ? s_hp[i][c]
                                   : (float)((s_frames[2 * i + c] >> 8) - (int32_t)dc[c]);
                x = biquad(&aa[1], biquad(&aa[0], x));
                if (++decim_n == MIC_SAMPLE_RATE / MIC_REC_RATE) {
                    decim_n = 0;
                    /* 24-bit -> 16-bit: full scale maps to full scale, so a
                     * take only clips if the mic itself is at 0 dBFS. */
                    int32_t v = (int32_t)lroundf(x / 256.0f);
                    if (v > 32767 || v < -32768) {
                        s_rec_clips++;
                        v = v > 0 ? 32767 : -32768;
                    }
                    if (s_rec_len > 0 && abs(v - s_rec_prev) > 12000) {
                        s_rec_jumps++;          /* sudden step: bit error? */
                    }
                    s_rec_prev = (int16_t)v;
                    s_rec[s_rec_len++] = (int16_t)v;
                }
            }
            if (s_rec_len >= s_rec_target) {
                s_recording = false;
                int pk = 0;
                for (size_t k = 0; k < s_rec_len; k++) {
                    int a = abs(s_rec[k]);
                    pk = a > pk ? a : pk;
                }
                ESP_LOGI(TAG, "recorded %u ms (%s), peak %.1f dBFS, %d clipped samples",
                         (unsigned)(s_rec_len * 1000 / MIC_REC_RATE),
                         s_hpf_on ? "filtered" : "unfiltered",
                         pk ? 20.0f * log10f(pk / 32768.0f) : -120.0f, s_rec_clips);
                ESP_LOGI(TAG, "take health: %d i2s overflows, %d dead blocks skipped, %d big jumps",
                         s_rx_ovf - s_rec_ovf0, s_rec_skipped, s_rec_jumps);
            }
        }
        /* Voice stream: active slot, high-passed, 24 -> 16 bit. */
        StreamBufferHandle_t sb = s_stream;
        if (sb && st.ok) {
            const int c = st.channel;
            for (size_t i = 0; i < n; i++) {
                int32_t v = (int32_t)lroundf(s_hp[i][c] / 256.0f);
                s_stream_buf[i] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
            }
            size_t want = n * sizeof(int16_t);
            size_t sent = xStreamBufferSend(sb, s_stream_buf, want, 0);
            if (sent < want) {
                s_stream_dropped += want - sent;
            }
        }

        st.recording = s_recording;
        st.rec_ms = s_rec_len * 1000 / MIC_REC_RATE;
        st.have_rec = !s_recording && s_rec_len > 0;

        portENTER_CRITICAL(&s_lock);
        s_st = st;
        portEXIT_CRITICAL(&s_lock);

        int64_t now = esp_log_timestamp();
        if (now - last_log >= LOG_EVERY_MS) {
            last_log = now;
            static int ovf_seen;
            const int ovf = s_rx_ovf;
            if (ovf != ovf_seen) {
                ESP_LOGW(TAG, "%d i2s overflows: audio lost", ovf - ovf_seen);
                ovf_seen = ovf;
            }
            const int c = st.channel < 0 ? 0 : st.channel;
            ESP_LOGI(TAG, "%s slot: rms %6.1f pk %6.1f | HPF %d Hz: rms %6.1f pk %6.1f dBFS%s",
                     c ? "R" : "L", st.rms_db[c], st.peak_db[c],
                     MIC_HPF_HZ, st.rms_hp_db[c], st.peak_hp_db[c],
                     st.ok ? "" : " | no signal");
        }
    }
}

esp_err_t mic_init(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    chan_cfg.dma_frame_num = FRAMES / 2;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, NULL, &s_rx), TAG, "i2s channel");

    const i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = BOARD_MIC_SCK,
            .ws = BOARD_MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = BOARD_MIC_SD,
        },
    };
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_rx, &std_cfg), TAG, "i2s std");
    const i2s_event_callbacks_t cbs = { .on_recv_q_ovf = on_rx_ovf };
    ESP_RETURN_ON_ERROR(i2s_channel_register_event_callback(s_rx, &cbs, NULL), TAG, "i2s cb");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_rx), TAG, "i2s enable");

    s_st.channel = -1;
    BaseType_t ok = xTaskCreatePinnedToCore(mic_task, "mic", 4096, NULL, 5, NULL, 1);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_LOGI(TAG, "INMP441 on I2S1: SCK IO%d, WS IO%d, SD IO%d @ %d Hz",
             BOARD_MIC_SCK, BOARD_MIC_WS, BOARD_MIC_SD, MIC_SAMPLE_RATE);
    return ESP_OK;
}

void mic_get_status(mic_status_t *st)
{
    portENTER_CRITICAL(&s_lock);
    *st = s_st;
    portEXIT_CRITICAL(&s_lock);
}

void mic_record(uint32_t ms)
{
    if (s_recording) {
        return;
    }
    if (ms > MIC_REC_MAX_MS) {
        ms = MIC_REC_MAX_MS;
    }
    if (!s_rec) {
        s_rec = malloc(MIC_REC_MAX_MS * MIC_REC_RATE / 1000 * sizeof(int16_t));
        if (!s_rec) {
            ESP_LOGE(TAG, "no memory for recording");
            return;
        }
    }
    audio_stop();
    s_rec_len = 0;
    s_rec_clips = 0;
    s_rec_ovf0 = s_rx_ovf;
    s_rec_skipped = 0;
    s_rec_jumps = 0;
    s_rec_target = ms * MIC_REC_RATE / 1000;
    s_recording = true;
    ESP_LOGI(TAG, "recording %u ms", (unsigned)ms);
}

void mic_stream_start(StreamBufferHandle_t sb)
{
    s_stream_dropped = 0;
    s_stream = sb;
}

void mic_stream_stop(void)
{
    s_stream = NULL;
}

uint32_t mic_stream_dropped(void)
{
    return s_stream_dropped;
}

void mic_set_hpf(bool on)
{
    s_hpf_on = on;
    ESP_LOGI(TAG, "high-pass on recordings: %s", on ? "on" : "off");
}

bool mic_get_hpf(void)
{
    return s_hpf_on;
}

bool mic_play(void)
{
    if (s_recording || s_rec_len == 0) {
        return false;
    }
    audio_play_pcm16(s_rec, s_rec_len, MIC_REC_RATE);
    return true;
}
