#!/usr/bin/env python3
"""Synthetic SiK telemetry radios with MAVLink on kraken_doa's UCA at 2.4 MHz:
  sik_gen.py OUT.cu8 [--rf 915.1e6] [--seconds 6] [--kbps 64] [--radius 0.12] [--seed 1] [--v1] [--snr 15]
Two networks: 25 (an aircraft, system 1, 60 deg, and its ground station, system
255, 200 deg, taking turns) and 77 (an aircraft, system 7, 310 deg), hopping over
channels inside the 2.4 MHz. 5 antennas, sample by sample; OUT.json = truth.
Air: preamble, 2D D4, then net ID, length, data + 2 byte trailer, CRC-16,
everything after the sync XORed with PN9 (README.md: how that was checked)."""
import argparse
import json
import struct

import numpy as np

CRC_EXTRA = {0: 50, 33: 104}


def pn9(n):
    s, o = 0x1FF, []
    for _ in range(n):
        b = 0
        for i in range(8):
            b |= (s & 1) << i
            s = (s >> 1) | (((s ^ (s >> 5)) & 1) << 8)
        o.append(b)
    return bytes(o)


def x25(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def mav(sysid, seq, msg, pl, v1=False):
    if v1:
        h = bytes([len(pl), seq & 255, sysid, 1, msg])
        return b'\xfe' + h + pl + struct.pack('<H', x25(h + pl + bytes([CRC_EXTRA[msg]])))
    pl = pl.rstrip(b'\0') or b'\0'
    h = bytes([len(pl), 0, 0, seq & 255, sysid, 1, msg & 255, msg >> 8 & 255, msg >> 16])
    return b'\xfd' + h + pl + struct.pack('<H', x25(h + pl + bytes([CRC_EXTRA[msg]])))


def crc_ibm(d, c=0xFFFF):
    for b in d:
        c ^= b << 8
        for _ in range(8):
            c = (c << 1 ^ 0x8005) & 0xFFFF if c & 0x8000 else c << 1 & 0xFFFF
    return c


def packet(net, body):
    body += b'\x34\x00'
    p = bytes([net >> 8, net & 255, len(body)]) + body
    p += struct.pack('>H', crc_ibm(p))
    p = bytes(a ^ b for a, b in zip(p, pn9(len(p))))
    return b'\x55' * 8 + b'\x2d\xd4' + p


def burst(data, kbps, fs=2.4e6):
    bits = np.unpackbits(np.frombuffer(data, np.uint8)) * 2.0 - 1
    n = int(len(bits) * fs / (kbps * 1e3))
    f = bits[np.minimum((np.arange(n) * kbps * 1e3 / fs).astype(int), len(bits) - 1)]
    w = max(3, int(fs / (kbps * 1e3) * 0.5))
    g = np.hanning(w + 2)[1:-1]
    f = np.convolve(f, g / g.sum(), 'same')
    return np.exp(2j * np.pi * np.cumsum(f) * min(kbps * 1e3, 158750) / fs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--rf', type=float, default=915.1e6)
    ap.add_argument('--seconds', type=float, default=6)
    ap.add_argument('--kbps', type=int, default=64)
    ap.add_argument('--radius', type=float, default=0.12)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--v1', action='store_true')
    ap.add_argument('--snr', type=float, default=15, help='dB in 200 kHz')
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    N = int(a.seconds * 2.4e6)
    sig = 1 / np.sqrt(2)
    x = (rng.normal(0, sig, (5, N)) + 1j * rng.normal(0, sig, (5, N))).astype(np.complex64)
    amp = 10 ** (a.snr / 20) * np.sqrt(200e3 / 2.4e6)

    def steer(b):
        phi = -2 * np.pi * np.arange(5) / 5
        return np.exp(2j * np.pi * a.radius * a.rf / 299792458 * np.cos(np.radians(b) - phi))

    src = [(25, 1, 60, 2, 0), (25, 255, 200, 6, 1), (77, 7, 310, 1, 0)]
    chans = [-900e3, -400e3, 100e3, 600e3, 1000e3]
    t, seq = 0.1, 0
    while t < a.seconds - 0.1:
        for i, (net, sysid, brg, typ, gcs) in enumerate(src):
            ms = [mav(sysid, seq, 0, struct.pack('<IBBBBB', 0, typ, 8 if gcs else 3, 0 if gcs else 0x81, 4, 3), a.v1)]
            if not gcs:
                pos = struct.pack('<IiiiihhhH', 1000, int(39.0175e7 + sysid * 1000 + seq * 10), int(-104.8935e7),
                                  2100000, 60000, 300, 400, 0, 9000)
                ms.append(mav(sysid, seq + 1, 33, pos, a.v1))
            s = burst(packet(net, b''.join(ms)), a.kbps) * amp
            n0 = int((t + 0.03 * i) * 2.4e6)
            if i == 2:                                   # overlaps network 25 in time, on another channel
                n0 = int((t + 0.005) * 2.4e6)
            f = chans[(seq + i * 2) % 5] + rng.uniform(-8e3, 8e3)
            s = s * np.exp(2j * np.pi * (f * np.arange(len(s)) / 2.4e6 + rng.random()))
            x[:, n0:n0 + len(s)] += np.outer(steer(brg), s)
        t += 0.1
        seq += 1
    q = np.empty((N, 5, 2), np.uint8)
    q[..., 0] = np.clip(np.round(x.real.T * 8 + 127.5), 0, 255)
    q[..., 1] = np.clip(np.round(x.imag.T * 8 + 127.5), 0, 255)
    q.tofile(a.out)
    truth = [{'id': f'Net {n} sys {s}', 'bearing': b} for n, s, b, _, _ in src]
    with open(a.out.rsplit('.', 1)[0] + '.json', 'w') as f:
        json.dump({'rate': 2.4e6, 'channels': 5, 'rf_hz': a.rf, 'radius_m': a.radius, 'truth': truth}, f)


if __name__ == '__main__':
    main()
