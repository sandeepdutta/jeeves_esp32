#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/*
 * INMP441 I2S MEMS microphone on I2S1 (I2S0 is taken by the DAC):
 * SCK IO18, WS IO19, SD IO23, 16 kHz. Both slots are read so the level
 * meter shows which one the mic answers on (L/R to GND = left slot).
 */

#define MIC_SAMPLE_RATE   16000
#define MIC_REC_RATE      8000      /* recordings are decimated to save RAM */
#define MIC_REC_MAX_MS    3000

typedef struct {
    bool ok;               /* one slot carries a live signal */
    int channel;           /* 0 = left slot, 1 = right slot, -1 none */
    float rms_db[2];       /* dBFS, per slot, last ~32 ms */
    float peak_db[2];
    int32_t raw[2];        /* last raw 32-bit word per slot */
    bool recording;
    int rec_ms;            /* recorded so far / length of the take */
    bool have_rec;
} mic_status_t;

esp_err_t mic_init(void);
void mic_get_status(mic_status_t *st);

/* Record ms (<= MIC_REC_MAX_MS) in the background. */
void mic_record(uint32_t ms);

/* Play the last take on the speaker, normalised. False if none. */
bool mic_play(void);
