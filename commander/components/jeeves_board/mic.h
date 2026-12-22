#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

/*
 * INMP441 I2S MEMS microphone on I2S1 (I2S0 is taken by the DAC):
 * SCK IO18, WS IO19, SD IO23, 16 kHz. Both slots are read so the level
 * meter shows which one the mic answers on (L/R to GND = left slot).
 */

#define MIC_SAMPLE_RATE   16000
#define MIC_REC_RATE      8000      /* recordings are decimated to save RAM */
#define MIC_REC_MAX_MS    3000
#define MIC_REC_LPF_HZ    3400      /* anti-alias low-pass before 8 kHz */
#define MIC_HPF_HZ        120       /* rumble filter (HVAC, handling, hum); also in ui.c bar label */

typedef struct {
    bool ok;               /* one slot carries a live signal */
    int channel;           /* 0 = left slot, 1 = right slot, -1 none */
    float rms_db[2];       /* dBFS, per slot, last ~16 ms, unfiltered */
    float peak_db[2];
    float rms_hp_db[2];    /* same after the MIC_HPF_HZ high-pass */
    float peak_hp_db[2];
    int32_t raw[2];        /* last raw 32-bit word per slot */
    bool recording;
    int rec_ms;            /* recorded so far / length of the take */
    bool have_rec;
} mic_status_t;

esp_err_t mic_init(void);
void mic_get_status(mic_status_t *st);

/* Record ms (<= MIC_REC_MAX_MS) in the background (high-passed). */
void mic_record(uint32_t ms);

/* Rumble high-pass on recordings (default on). Readings show both. */
void mic_set_hpf(bool on);
bool mic_get_hpf(void);

/* Play the last take on the speaker, normalised. False if none. */
bool mic_play(void);

/*
 * Live stream for voice: MIC_SAMPLE_RATE, 16-bit signed mono, through the
 * MIC_HPF_HZ rumble filter (always on here), no other processing. Each
 * ~16 ms block is written to sb without blocking; what doesn't fit is
 * dropped and counted, so a slow reader never stalls the mic.
 */
void mic_stream_start(StreamBufferHandle_t sb);
void mic_stream_stop(void);
uint32_t mic_stream_dropped(void);   /* bytes dropped since start */
