# Jeeves voice protocol v1 (Commander → robot, TCP)

Push-to-talk voice commands from the Jeeves Commander (ESP32 handheld,
`jeeves_esp32/commander`, robot app) to the robot. The Commander streams
microphone audio while the push-to-talk button is held. The robot transcribes
the audio, turns it into a robot command, and sends back what it heard and
what it will do, for the Commander to show on its screen.

This document covers the firmware side and the wire format. The robot side
(a ROS node in `jeeves_pkg`, then Gemma 4 E4B for speech and command parsing)
is being built to match it on the robot. Until that exists, test against the
reference server at the end of this document.

The joystick `/cmd_vel` link over micro-ROS (UDP) is separate and unchanged.
Voice uses its own TCP connection.

## Summary

| Item | Value |
|------|-------|
| Transport | TCP. The Commander connects; the robot listens |
| Robot port | **8889** (new Kconfig option, see below) |
| Connections | **One connection per utterance**: open on button press, close after the result |
| Audio | PCM, signed 16-bit little-endian, mono, **16000 Hz** |
| Byte order | Little-endian for every integer |
| Longest utterance | 30 s. The Commander stops at 30 s even if the button is still held |

## Configuration (Kconfig, robot app)

| Option | Default | Notes |
|--------|---------|-------|
| `CONFIG_COMMANDER_VOICE_HOST` | `""` (empty = use `CONFIG_MICRO_ROS_AGENT_IP`) | Robot IP. The robot is normally the micro-ROS agent host too |
| `CONFIG_COMMANDER_VOICE_PORT` | `8889` | TCP port |

On the robot's network, `sdkconfig.local` needs:

```
CONFIG_MICRO_ROS_AGENT_IP="192.168.1.124"
CONFIG_MICRO_ROS_AGENT_PORT="8887"
```

The robot already runs a micro-ROS agent on UDP 8887. TCP 8888 is the old
M5Stick audio bridge. Don't use either for voice.

## Frames

Each message in either direction is a frame:

```
offset  size  field
0       1     type    (u8)
1       2     length  (u16, little-endian): number of payload bytes, 0..4096
3       n     payload
```

Frames are packed back to back on the TCP stream. A frame can be split across
`recv()` calls, and one `recv()` can hold several frames, so read the 3-byte
header and then exactly `length` payload bytes. Reject any frame with
`length` > 4096.

### Commander → robot

| Type | Name | Payload |
|------|------|---------|
| `0x01` | START | See below. Always the first frame on a connection |
| `0x02` | AUDIO | PCM samples, s16le. Even length, 2..4096 bytes. 20–64 ms per frame works well (640–2048 bytes) |
| `0x03` | END | `reason` (u8): 0 = button released, 1 = hit the 30 s limit, 2 = cancelled (see below) |

START payload (12 bytes plus the name):

```
offset  size  field
0       4     magic        "JVOX" (ASCII, 4 bytes, no terminator)
4       1     version      1
5       1     format       1 = PCM s16le (the only format in v1)
6       1     channels     1
7       1     reserved     0
8       4     sample_rate  u32, 16000
12      n     device name  UTF-8, no terminator, e.g. "commander" (may be empty)
```

### Robot → Commander

| Type | Name | Payload |
|------|------|---------|
| `0x82` | RESULT | See below. Exactly one per connection; the robot closes the connection after sending it |

RESULT payload:

```
offset  size  field
0       1     status       u8, see table
1       2     heard_len    u16
3       h     heard        UTF-8 transcript, e.g. "move forward two feet" (may be empty)
3+h     2     reply_len    u16
5+h     r     reply        UTF-8 short text for the screen, e.g. "Moving forward 0.61 m"
```

The strings are not NUL-terminated. Copy them into a buffer and terminate
them before display. Either may contain non-ASCII characters; replacing any
glyph the font lacks is fine.

| Status | Meaning | Suggested screen |
|--------|---------|------------------|
| 0 | Command accepted, the robot is acting on it | `heard` plus `reply` |
| 1 | Speech heard, but it's not a command the robot can do (includes unknown places) | `heard` plus `reply` (the reason) |
| 2 | No speech in the audio | "Didn't catch that" |
| 3 | Robot-side error (speech model offline, bad START, ...) | `reply` |

Unknown frame types from the robot: skip their payload and keep reading.
Future versions may add frames.

## Sequence

```
Commander                                   Robot
  | button down: start capturing audio        |
  | TCP connect -----------------------------> |
  | START -----------------------------------> |
  | AUDIO (buffered audio from the press) ---> |
  | AUDIO ... (live, while the button is held)>|
  | button up                                  |
  | END(reason 0) ---------------------------> |
  |                                            |  transcribe + parse, ~1 s
  | <--------------------------------- RESULT  |
  | <----------------------------------- close |
  | close                                      |
```

## Firmware requirements

1. **No lost first word.** Start capturing the moment the button goes down,
   into a buffer, while the TCP connection is being made. Send that buffered
   audio first, then continue live. Allow for at least 0.5 s of buffered audio
   (16 kB). If the connection can't be made within 2 s, discard the audio and
   show "Robot not reachable".
2. **Cancel short presses.** A press shorter than 0.3 s is a mis-press: send
   END with reason 2 (or just close, if not yet connected) and show nothing.
   The robot ignores cancelled utterances and still sends a RESULT; wait for
   it briefly, or just close.
3. **30 s limit.** At 30 s of audio, send END with reason 1, even if the
   button is still held. The speech model can't take more.
4. **Wait for RESULT** for up to 15 s after END, then show "No answer from
   robot" and close. Don't start a new utterance on the same connection;
   each press opens a new one.
5. **Microphone format.** The INMP441 runs natively at 16 kHz, so send it at
   16 kHz:
   - Take the 24 data bits (the low byte of each 32-bit word floats high, as in
     `mic.c`), and keep the top 16 bits as s16.
   - Keep the 120 Hz high-pass (it removes rumble).
   - **Don't** use the bring-up recorder's 3.4 kHz low-pass or 8 kHz
     decimation: speech recognition is noticeably better with the full 8 kHz
     bandwidth.
   - **Don't** normalise, compress or apply automatic gain. The robot wants the
     raw level. Clipping is better than pumping.
6. **Socket hygiene.** Set `TCP_NODELAY`, use a send timeout (2 s) so a dead
   Wi-Fi link can't block the audio task forever, and always close the
   socket. If any socket call fails mid-utterance, show "Connection lost" and
   drop the utterance; the next press starts fresh.
7. **Screen states:** Listening (button held, ideally with a level bar) →
   Thinking (after END) → result (status table above) for a few seconds →
   idle. The existing "Voice: not set up" label can become this status line.
8. **Which button** is push-to-talk is the user's choice: ask them.
   Joystick driving keeps working while talking.

Bandwidth is 32 kB/s while talking, trivial for Wi-Fi. The robot may take a
moment to accept a connection while it is still processing a previous
utterance; the 2 s connect timeout covers that.

## Reference server (for firmware testing without the robot)

Python 3, standard library only. Run it on any machine on the same network,
point `CONFIG_COMMANDER_VOICE_HOST` at that machine, and press the button. It
saves each utterance as `utt_NN.wav` (listen to them to check level and
quality) and replies with a status 0 RESULT naming the length it received.

```python
#!/usr/bin/env python3
"""Reference robot side of the Jeeves voice protocol v1, for firmware testing.
Saves each utterance to utt_NN.wav and replies with a canned RESULT."""
import math
import socket
import struct
import sys
import wave

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8889


def recv_exact(conn, n):
    buf = b''
    while len(buf) < n:
        data = conn.recv(n - len(buf))
        if not data:
            raise ConnectionError('closed by Commander')
        buf += data
    return buf


def read_frame(conn):
    ftype, length = struct.unpack('<BH', recv_exact(conn, 3))
    if length > 4096:
        raise ValueError(f'frame too long: {length}')
    return ftype, recv_exact(conn, length)


def result_frame(status, heard, reply):
    h, r = heard.encode(), reply.encode()
    payload = struct.pack('<BH', status, len(h)) + h + struct.pack('<H', len(r)) + r
    return struct.pack('<BH', 0x82, len(payload)) + payload


srv = socket.create_server(('0.0.0.0', PORT))
print(f'listening on TCP {PORT}')
n = 0
while True:
    conn, addr = srv.accept()
    conn.settimeout(5.0)
    try:
        ftype, p = read_frame(conn)
        if ftype != 0x01 or p[:4] != b'JVOX':
            raise ValueError('first frame is not START')
        version, fmt, channels, _, rate = struct.unpack('<BBBBI', p[4:12])
        print(f'{addr[0]} START v{version} format {fmt} channels {channels} '
              f'{rate} Hz name {p[12:].decode(errors="replace")!r}')
        pcm, reason = bytearray(), None
        while reason is None:
            ftype, p = read_frame(conn)
            if ftype == 0x02:
                pcm += p
            elif ftype == 0x03:
                reason = p[0]
        secs = len(pcm) / 2 / rate
        peak = max((abs(s) for (s,) in struct.iter_unpack('<h', pcm)), default=0)
        print(f'  END reason {reason}: {secs:.2f} s, peak {peak} '
              f'({20 * math.log10(max(peak, 1) / 32768):.1f} dBFS)')
        if reason != 2:
            with wave.open(f'utt_{n:02d}.wav', 'wb') as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(rate)
                w.writeframes(pcm)
            print(f'  saved utt_{n:02d}.wav')
            n += 1
        conn.sendall(result_frame(0, f'test server: {secs:.1f} s received',
                                  'Protocol OK'))
    except Exception as e:
        print('  error:', e)
    finally:
        conn.close()
```

Good signs in its output: the first word is audible at the very start of
each WAV, durations match how long the button was held, and speech peaks at
roughly −6 to −25 dBFS.
