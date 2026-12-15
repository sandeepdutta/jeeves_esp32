#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/*
 * Speaker test audio: 8-bit samples streamed to the internal DAC (GPIO26)
 * feeding the FM8002E amplifier (enabled via GPIO4, active low).
 * All play functions are non-blocking; a new request interrupts the current one.
 */

esp_err_t audio_init(void);

void audio_set_volume(int percent);          /* 0-100 */
int audio_get_volume(void);

void audio_play_tone(uint32_t freq_hz, uint32_t duration_ms);
void audio_play_sweep(uint32_t from_hz, uint32_t to_hz, uint32_t duration_ms);
void audio_play_scale(void);
void audio_play_melody(void);
void audio_play_noise(uint32_t duration_ms);
void audio_play_click(void);
void audio_stop(void);

/* Play 16-bit mono PCM at rate Hz, normalised to the current volume.
 * buf must stay valid until playback ends. */
void audio_play_pcm16(const int16_t *buf, size_t len, uint32_t rate);

/* True while sound is being produced. */
bool audio_is_playing(void);
