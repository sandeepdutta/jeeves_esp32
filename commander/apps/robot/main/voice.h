#pragma once

#include <stdint.h>

/*
 * Push-to-talk voice on button 2 (top), Jeeves voice protocol v1 over TCP
 * (commander/tcp_voice_protocol.md). Hold to talk, release to send:
 *
 *   press    capture starts at once into a 1 s buffer while connecting
 *            (so the first word isn't lost); START, then the buffered and
 *            live audio as AUDIO frames (16 kHz s16le mono, rumble-filtered)
 *   release  END(0); a press under 0.3 s is cancelled and shows nothing;
 *            30 s of audio sends END(1)
 *   then     wait up to 15 s for the robot's RESULT (heard + reply), show it
 */

typedef enum {
    VOICE_IDLE,
    VOICE_LISTENING,    /* button held, audio captured / streaming */
    VOICE_THINKING,     /* END sent, waiting for RESULT */
    VOICE_RESULT,       /* .status, .heard, .reply valid */
    VOICE_ERROR,        /* .reply says what went wrong */
} voice_state_t;

typedef struct {
    voice_state_t state;
    uint32_t ms;            /* audio captured in this utterance */
    uint8_t status;         /* RESULT status: 0 ok, 1 not a command, 2 no speech, 3 robot error */
    char heard[128];
    char reply[128];
} voice_status_t;

void voice_start(void);
void voice_get(voice_status_t *st);
