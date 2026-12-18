#!/usr/bin/env python3
"""Reference robot side of the Jeeves voice protocol v1, for firmware testing.
Saves each utterance to utt_NN.wav and replies with a canned RESULT."""
import math
import socket
import struct
import sys
import wave

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8886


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
