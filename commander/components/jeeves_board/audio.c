#include <math.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

#include "audio.h"
#include "board.h"

#include "driver/dac_continuous.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "audio";

#define SAMPLE_RATE     CONFIG_COMMANDER_AUDIO_SAMPLE_RATE
#define DMA_DESC_NUM    4
#define DMA_BUF_SIZE    512
#define CHUNK           256                     /* samples rendered per write */
#define FADE_MS         5                       /* attack/release ramp, avoids clicks */
#define DAC_MID         128
#define HPF_CUTOFF_HZ   250.0f                  /* see render(): limits bass current */

typedef enum {
    CMD_STOP,
    CMD_TONE,
    CMD_SWEEP,
    CMD_SCALE,
    CMD_MELODY,
    CMD_NOISE,
    CMD_CLICK,
    CMD_PCM,
    CMD_CUE,
} audio_cmd_type_t;

typedef struct {
    audio_cmd_type_t type;
    uint32_t f0, f1, ms;
    const int16_t *pcm;
    size_t len;
} audio_cmd_t;

static dac_continuous_handle_t s_dac;
static QueueHandle_t s_queue;
static volatile int s_volume = 70;
static volatile bool s_playing;
static uint8_t s_buf[CHUNK];
static float s_hpf_x, s_hpf_y;                  /* high-pass filter state */

/* -------------------------------------------------------------------------- */

static void amp_enable(bool on)
{
    gpio_set_level(BOARD_AMP_EN, on ? 0 : 1);   /* active low */
}

static void write_samples(const uint8_t *buf, size_t len)
{
    dac_continuous_write(s_dac, (uint8_t *)buf, len, NULL, -1);
}

/* Fill every DMA buffer with mid-scale so the ring idles silently. */
static void write_silence(void)
{
    memset(s_buf, DAC_MID, sizeof(s_buf));
    for (int i = 0; i < (DMA_DESC_NUM * DMA_BUF_SIZE) / CHUNK + 1; i++) {
        write_samples(s_buf, sizeof(s_buf));
    }
}

static bool interrupted(void)
{
    audio_cmd_t peek;
    return xQueuePeek(s_queue, &peek, 0) == pdTRUE;
}

/*
 * Render a tone (sine, exponential sweep when f0 != f1) or white noise for
 * duration ms. Returns false if a new command arrived and playback was cut.
 */
/* a = RC / (RC + dt) */
#define HPF_A (1.0f / (1.0f + 2.0f * (float)M_PI * HPF_CUTOFF_HZ / SAMPLE_RATE))

static bool render(float f0, float f1, uint32_t ms, bool noise)
{
    const uint32_t total = (uint64_t)SAMPLE_RATE * ms / 1000;
    const uint32_t fade = SAMPLE_RATE * FADE_MS / 1000;
    const float ratio = (f0 > 0 && f1 > 0) ? f1 / f0 : 1.0f;
    float phase = 0;
    uint32_t i = 0;

    while (i < total) {
        if (interrupted()) {
            return false;
        }
        /* volume 0-100 % maps into 0..AUDIO_MAX_AMPLITUDE % of full scale */
        const float amp = 127.0f * CONFIG_COMMANDER_AUDIO_MAX_AMPLITUDE / 100.0f * s_volume / 100.0f;
        size_t n = 0;
        for (; n < CHUNK && i < total; n++, i++) {
            float env = 1.0f;
            if (i < fade) {
                env = (float)i / fade;
            } else if (total - i < fade) {
                env = (float)(total - i) / fade;
            }
            float v;
            if (noise) {
                v = ((int32_t)(esp_random() & 0xFFFF) - 32768) / 32768.0f;
            } else {
                float f = (ratio == 1.0f) ? f0 : f0 * powf(ratio, (float)i / total);
                phase += 2.0f * (float)M_PI * f / SAMPLE_RATE;
                if (phase > 2.0f * (float)M_PI) {
                    phase -= 2.0f * (float)M_PI;
                }
                v = sinf(phase);
            }
            /*
             * First-order high-pass. The small speaker can't reproduce bass
             * anyway, and on USB power low-frequency drive near the cap
             * (100 Hz at 35 % FS) browns the board out; 300 Hz+ is fine.
             */
            const float x = v * amp * env;
            s_hpf_y = HPF_A * (s_hpf_y + x - s_hpf_x);
            s_hpf_x = x;
            int s = DAC_MID + (int)lroundf(s_hpf_y);
            s_buf[n] = (uint8_t)(s < 0 ? 0 : (s > 255 ? 255 : s));
        }
        write_samples(s_buf, n);
    }
    return true;
}

/*
 * Resample (linear) 16-bit PCM to the DAC rate and play it.
 *
 * With the amplitude ceiling the DAC has only ~+-30 steps at the peak, and
 * speech sits ~20 dB under its peaks, i.e. 2-4 steps: audible as gritty
 * "saturation". So:
 *  - peak-normalise, then compress (instant attack, 120 ms release,
 *    threshold -20 dB, 3:1) with make-up gain so the loudest part still
 *    lands at the ceiling but quiet parts use many more DAC steps;
 *
 * No dither: with speech at only ~3 DAC steps rms, +-1 step of TPDF
 * dither was an obvious hiss, worse than the grit it removed.
 */
#define COMP_THRESH     0.1f            /* -20 dBFS (of the take's peak) */
#define COMP_RATIO      3.0f
#define COMP_RELEASE_MS 120.0f

#define PCM_NORM_FLOOR_DBFS -20.0f

static bool render_pcm(const int16_t *pcm, size_t len, uint32_t rate)
{
    const float rel = expf(-1.0f / (COMP_RELEASE_MS / 1000.0f * SAMPLE_RATE));
    const float exponent = 1.0f / COMP_RATIO - 1.0f;
    const float makeup = 1.0f / powf(COMP_THRESH, 1.0f - 1.0f / COMP_RATIO);
    float env = 0;
    double sumsq = 0;
    /* Normalise to the take's peak, but never boost more than a take
     * peaking at PCM_NORM_FLOOR_DBFS would get: a silent take would
     * otherwise turn room noise into full-scale hiss. */
    int peak = (int)(32768.0f * powf(10.0f, PCM_NORM_FLOOR_DBFS / 20.0f));
    for (size_t i = 0; i < len; i++) {
        int a = abs(pcm[i]);
        if (a > peak) {
            peak = a;
        }
    }
    const float step = (float)rate / SAMPLE_RATE;
    const uint32_t total = (uint32_t)((len - 1) / step);
    const uint32_t fade = SAMPLE_RATE * FADE_MS / 1000;
    uint32_t i = 0;

    while (i < total) {
        if (interrupted()) {
            return false;
        }
        const float amp = 127.0f * CONFIG_COMMANDER_AUDIO_MAX_AMPLITUDE / 100.0f * s_volume / 100.0f;
        size_t n = 0;
        for (; n < CHUNK && i < total; n++, i++) {
            float pos = i * step;
            size_t k = (size_t)pos;
            float frac = pos - k;
            float v = (pcm[k] + (pcm[k + 1] - pcm[k]) * frac) / peak;   /* -1..1 */

            /* peak-following compressor; output never exceeds 1 */
            float a = fabsf(v);
            env = a > env ? a : env * rel;
            float g = env > COMP_THRESH ? powf(env / COMP_THRESH, exponent) : 1.0f;
            v *= g * makeup;

            float fenv = 1.0f;
            if (i < fade) {
                fenv = (float)i / fade;
            } else if (total - i < fade) {
                fenv = (float)(total - i) / fade;
            }
            const float x = v * amp * fenv;
            s_hpf_y = HPF_A * (s_hpf_y + x - s_hpf_x);
            s_hpf_x = x;
            sumsq += (double)s_hpf_y * s_hpf_y;
            int s = DAC_MID + (int)lroundf(s_hpf_y);
            s_buf[n] = (uint8_t)(s < 0 ? 0 : (s > 255 ? 255 : s));
        }
        write_samples(s_buf, n);
    }
    ESP_LOGI(TAG, "pcm playback: ceiling +-%.0f DAC steps, speech rms %.1f steps",
             127.0f * CONFIG_COMMANDER_AUDIO_MAX_AMPLITUDE / 100.0f * s_volume / 100.0f,
             total ? sqrt(sumsq / total) : 0.0);
    return true;
}

static bool rest(uint32_t ms)
{
    return render(0, 0, ms, false);     /* f=0 -> flat mid-scale */
}

typedef struct {
    uint16_t hz;    /* 0 = rest */
    uint16_t ms;
} note_t;

static bool play_notes(const note_t *notes, size_t count)
{
    for (size_t i = 0; i < count; i++) {
        bool ok = notes[i].hz ? render(notes[i].hz, notes[i].hz, notes[i].ms, false)
                              : rest(notes[i].ms);
        if (!ok || !rest(25)) {
            return false;
        }
    }
    return true;
}

/* C major scale, C5..C6 */
static const note_t SCALE[] = {
    {523, 220}, {587, 220}, {659, 220}, {698, 220},
    {784, 220}, {880, 220}, {988, 220}, {1047, 400},
};

/* A short original start-up style jingle. */
static const note_t MELODY[] = {
    {659, 140}, {784, 140}, {988, 140}, {1319, 280}, {0, 80},
    {1175, 140}, {988, 140}, {1047, 140}, {880, 280}, {0, 80},
    {784, 140}, {880, 140}, {988, 140}, {1047, 140}, {1175, 140},
    {1319, 140}, {1568, 450},
};

/* ------------------------------------------------------------- chime cues */

/*
 * A cue is up to 4 chime notes. Each starts at its own time and rings
 * (exponential decay) into the next, like a struck bell or a glockenspiel,
 * instead of the hard on/off of a test tone. Pitches stay at 500 Hz and up:
 * the small speaker can't do less, and bass is what browns out USB power.
 */
#define CUE_VOICES      4
#define CHIME_ATTACK_MS 4
#define CHIME_RELEASE_MS 12
#define CHIME_H2        0.22f       /* 2nd harmonic: warmth, carries on a tiny speaker */
#define CHIME_GAIN      0.62f       /* per voice, so overlapping notes don't clip */

typedef struct {
    uint16_t at_ms;     /* start, from the beginning of the cue */
    uint16_t hz;
    uint16_t hz_end;    /* 0 = steady; else glide to this over the note */
    uint16_t ms;        /* length including the ring-out */
    uint16_t tau_ms;    /* decay time constant */
} chime_t;

typedef struct {
    chime_t n[CUE_VOICES];
    int count;
    float gain;         /* 0 = full (1.0); below 1 for quiet cues */
} cue_def_t;

/* Note names: B4 494, C5 523, Eb5 622, E5 659, G5 784, A5 880, B5 988,
 * C6 1047, D6 1175, E6 1319, F#6 1480, G6 1568, A6 1760. */
static const cue_def_t CUES[] = {
    [AUDIO_CUE_STARTUP] = { .count = 3, .n = {
        {   0,  523,    0, 450, 160 },          /* C5 */
        { 150,  784,    0, 450, 160 },          /* G5 */
        { 300, 1319,    0, 800, 300 },          /* E6, rings out */
    } },
    [AUDIO_CUE_HEARD] = { .count = 4, .n = {
        {   0,  784,    0, 300, 110 },          /* G5 */
        {  75,  988,    0, 300, 110 },          /* B5 */
        { 150, 1175,    0, 400, 150 },          /* D6 */
        { 260, 1760,    0, 700, 280 },          /* A6: the 9th, open, "on it..." */
    } },
    [AUDIO_CUE_PARDON] = { .count = 3, .n = {
        {   0, 1047,    0, 260, 100 },          /* C6 */
        { 140,  880,    0, 260, 100 },          /* A5: dip */
        { 280,  988, 1480, 520, 260 },          /* B5 sliding up to F#6: "?" */
    } },
    [AUDIO_CUE_SUCCESS] = { .count = 3, .n = {
        {   0, 1047,    0, 250,  90 },          /* C6 */
        {  90, 1319,    0, 250,  90 },          /* E6 */
        { 180, 1568,    0, 700, 260 },          /* G6, bright finish */
    } },
    [AUDIO_CUE_FAILURE] = { .count = 3, .n = {
        {   0,  784,    0, 380, 150 },          /* G5 */
        { 220,  622,    0, 380, 150 },          /* Eb5 */
        { 440,  523,  494, 750, 320 },          /* C5, sagging flat */
    } },
    [AUDIO_CUE_NEUTRAL] = { .count = 2, .n = {
        {   0, 1047,    0, 260,  90 },          /* C6 */
        { 160,  784,    0, 600, 220 },          /* G5, settles */
    } },
    /* Two quick upward chirps, softer than the cues: feedback for a button
     * press. The first starts after 40 ms of silence: the amplifier is only
     * switched on 5 ms before playback and needs longer than that to come
     * up, which swallowed most of a shorter, earlier chirp. */
    [AUDIO_CUE_TWEET] = { .count = 2, .gain = 0.6f, .n = {
        {  40, 1800, 2700,  80,  60 },
        { 135, 2100, 3100,  95,  70 },
    } },
};

static bool render_cue(const cue_def_t *c)
{
    uint32_t total_ms = 0;
    for (int v = 0; v < c->count; v++) {
        const uint32_t end = c->n[v].at_ms + c->n[v].ms;
        total_ms = end > total_ms ? end : total_ms;
    }
    const uint32_t total = (uint64_t)SAMPLE_RATE * total_ms / 1000;
    const float atk = SAMPLE_RATE * CHIME_ATTACK_MS / 1000.0f;
    const float rel = SAMPLE_RATE * CHIME_RELEASE_MS / 1000.0f;
    float phase[CUE_VOICES] = { 0 };
    uint32_t start[CUE_VOICES], len[CUE_VOICES];
    float decay[CUE_VOICES], env_tail[CUE_VOICES];
    for (int v = 0; v < c->count; v++) {
        start[v] = (uint64_t)SAMPLE_RATE * c->n[v].at_ms / 1000;
        len[v] = (uint64_t)SAMPLE_RATE * c->n[v].ms / 1000;
        decay[v] = expf(-1000.0f / (SAMPLE_RATE * (float)c->n[v].tau_ms));  /* per sample */
        env_tail[v] = 1.0f;
    }

    uint32_t i = 0;
    while (i < total) {
        if (interrupted()) {
            return false;
        }
        const float amp = 127.0f * CONFIG_COMMANDER_AUDIO_MAX_AMPLITUDE / 100.0f * s_volume / 100.0f;
        size_t n = 0;
        for (; n < CHUNK && i < total; n++, i++) {
            float mix = 0;
            for (int v = 0; v < c->count; v++) {
                if (i < start[v] || i >= start[v] + len[v]) {
                    continue;
                }
                const uint32_t t = i - start[v];
                const chime_t *nt = &c->n[v];
                float f = nt->hz;
                if (nt->hz_end) {
                    f += ((float)nt->hz_end - nt->hz) * t / len[v];
                }
                phase[v] += 2.0f * (float)M_PI * f / SAMPLE_RATE;
                if (phase[v] > 2.0f * (float)M_PI) {
                    phase[v] -= 2.0f * (float)M_PI;
                }
                /* attack ramp, exponential ring, short release at the end */
                float env = env_tail[v];
                env_tail[v] *= decay[v];
                if (t < atk) {
                    env *= t / atk;
                }
                if (len[v] - t < rel) {
                    env *= (len[v] - t) / rel;
                }
                const float sn = sinf(phase[v]), cs = cosf(phase[v]);
                mix += env * (sn + CHIME_H2 * 2.0f * sn * cs) / (1.0f + CHIME_H2);
            }
            mix *= CHIME_GAIN * (c->gain > 0 ? c->gain : 1.0f);
            mix = mix > 1.0f ? 1.0f : (mix < -1.0f ? -1.0f : mix);
            const float x = mix * amp;
            s_hpf_y = HPF_A * (s_hpf_y + x - s_hpf_x);
            s_hpf_x = x;
            int sv = DAC_MID + (int)lroundf(s_hpf_y);
            s_buf[n] = (uint8_t)(sv < 0 ? 0 : (sv > 255 ? 255 : sv));
        }
        write_samples(s_buf, n);
    }
    return true;
}

static void audio_task(void *arg)
{
    (void)arg;
    audio_cmd_t cmd;
    while (true) {
        xQueueReceive(s_queue, &cmd, portMAX_DELAY);
        if (cmd.type == CMD_STOP) {
            amp_enable(false);
            s_playing = false;
            continue;
        }
        s_playing = true;
        s_hpf_x = s_hpf_y = 0;
        amp_enable(true);
        vTaskDelay(pdMS_TO_TICKS(5));

        switch (cmd.type) {
        case CMD_TONE:
            render(cmd.f0, cmd.f0, cmd.ms, false);
            break;
        case CMD_SWEEP:
            render(cmd.f0, cmd.f1, cmd.ms, false);
            break;
        case CMD_SCALE:
            play_notes(SCALE, sizeof(SCALE) / sizeof(SCALE[0]));
            break;
        case CMD_MELODY:
            play_notes(MELODY, sizeof(MELODY) / sizeof(MELODY[0]));
            break;
        case CMD_NOISE:
            render(0, 0, cmd.ms, true);
            break;
        case CMD_CLICK:
            render(2000, 2000, 12, false);
            break;
        case CMD_PCM:
            render_pcm(cmd.pcm, cmd.len, cmd.f0);
            break;
        case CMD_CUE:
            if (cmd.f0 < sizeof(CUES) / sizeof(CUES[0])) {
                render_cue(&CUES[cmd.f0]);
            }
            break;
        default:
            break;
        }

        write_silence();
        if (uxQueueMessagesWaiting(s_queue) == 0) {
            amp_enable(false);
            s_playing = false;
        }
    }
}

static void send(audio_cmd_type_t type, uint32_t f0, uint32_t f1, uint32_t ms)
{
    if (!s_queue) {
        return;
    }
    audio_cmd_t cmd = { .type = type, .f0 = f0, .f1 = f1, .ms = ms };
    xQueueReset(s_queue);              /* newest request wins */
    xQueueSend(s_queue, &cmd, 0);
}

/* -------------------------------------------------------------------------- */

esp_err_t audio_init(void)
{
    const gpio_config_t amp = {
        .pin_bit_mask = 1ULL << BOARD_AMP_EN,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&amp), TAG, "amp gpio");
    amp_enable(false);

    const dac_continuous_config_t cfg = {
        .chan_mask = DAC_CHANNEL_MASK_CH1,      /* GPIO26 */
        .desc_num = DMA_DESC_NUM,
        .buf_size = DMA_BUF_SIZE,
        .freq_hz = SAMPLE_RATE,
        .offset = 0,
        .clk_src = DAC_DIGI_CLK_SRC_DEFAULT,
        .chan_mode = DAC_CHANNEL_MODE_SIMUL,
    };
    ESP_RETURN_ON_ERROR(dac_continuous_new_channels(&cfg, &s_dac), TAG, "dac channels");
    ESP_RETURN_ON_ERROR(dac_continuous_enable(s_dac), TAG, "dac enable");
    write_silence();

    s_queue = xQueueCreate(1, sizeof(audio_cmd_t));
    ESP_RETURN_ON_FALSE(s_queue, ESP_ERR_NO_MEM, TAG, "queue");
    BaseType_t ok = xTaskCreatePinnedToCore(audio_task, "audio", 4096, NULL, 6, NULL, 1);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");

    ESP_LOGI(TAG, "DAC on GPIO%d @ %d Hz, amp enable GPIO%d (active low)",
             BOARD_AUDIO_DAC_GPIO, SAMPLE_RATE, BOARD_AMP_EN);
    return ESP_OK;
}

void audio_set_volume(int percent)
{
    s_volume = percent < 0 ? 0 : (percent > 100 ? 100 : percent);
}

int audio_get_volume(void)
{
    return s_volume;
}

bool audio_is_playing(void)
{
    return s_playing;
}

void audio_play_tone(uint32_t freq_hz, uint32_t duration_ms) { send(CMD_TONE, freq_hz, 0, duration_ms); }
void audio_play_sweep(uint32_t from_hz, uint32_t to_hz, uint32_t duration_ms) { send(CMD_SWEEP, from_hz, to_hz, duration_ms); }
void audio_play_scale(void) { send(CMD_SCALE, 0, 0, 0); }
void audio_play_melody(void) { send(CMD_MELODY, 0, 0, 0); }
void audio_play_noise(uint32_t duration_ms) { send(CMD_NOISE, 0, 0, duration_ms); }
void audio_play_click(void) { send(CMD_CLICK, 0, 0, 0); }
void audio_stop(void) { send(CMD_STOP, 0, 0, 0); }
void audio_play_cue(audio_cue_t cue) { send(CMD_CUE, (uint32_t)cue, 0, 0); }

void audio_play_pcm16(const int16_t *buf, size_t len, uint32_t rate)
{
    if (!s_queue || !buf || len < 2) {
        return;
    }
    audio_cmd_t cmd = { .type = CMD_PCM, .f0 = rate, .pcm = buf, .len = len };
    xQueueReset(s_queue);
    xQueueSend(s_queue, &cmd, 0);
}
