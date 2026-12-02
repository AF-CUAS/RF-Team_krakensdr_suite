#!/usr/bin/env python3
"""Synthetic Bluetooth legacy Remote ID (ASTM F3411) of two drones on
kraken_doa's UCA at 2.4 MHz, channel 37 (2402 MHz):
  rid_gen.py OUT.cu8 [--seconds 4] [--snr 18] [--offset 0]
Drone 1 at 40 deg, drone 2 at 220 deg. 5 antennas, sample by sample;
OUT.json = truth. Air: Bluetooth Core, LE 1M."""
import argparse
import json
import struct

import numpy as np


def whiten(bits, ch):
    # Core spec: x^7 + x^4 + 1, position 0 = 1, positions 1..6 = the channel, MSB first
    r = [1] + [(ch >> (5 - i)) & 1 for i in range(6)]
    o = []
    for b in bits:
        w = r[6]
        o.append(b ^ w)
        r = [w, r[0], r[1], r[2], r[3] ^ w, r[4], r[5]]
    return o


def crc24(bits):
    r = [(0x555555 >> i) & 1 for i in range(24)]
    for b in bits:
        f = r[23] ^ b
        n = [f] + r[:23]
        for p in (1, 3, 4, 6, 9, 10):
            n[p] ^= f
        r = n
    return [r[23 - i] for i in range(24)]


def lsb(d):
    return [(b >> i) & 1 for b in d for i in range(8)]


def adv(mac, msg, cnt):
    ad = bytes([0x1E, 0x16, 0xFA, 0xFF, 0x0D, cnt & 255]) + msg
    pdu = bytes([0x42, 6 + len(ad)]) + bytes(mac[::-1]) + ad
    b = lsb(pdu)
    return lsb(b'\xaa' + struct.pack('<I', 0x8E89BED6)) + whiten(b + crc24(b), 37)


def basic(sn, typ):
    return bytes([0x02, 0x10 | typ]) + sn.encode().ljust(20, b'\0') + b'\0\0\0'


def location(la, lo, trk, spd, alt, h):
    e = trk >= 180
    return struct.pack('<BBBBbiiHHHBBHBB', 0x12, 2 << 4 | (2 if e else 0), trk - 180 if e else trk, int(spd * 4), 2,
                       int(la * 1e7), int(lo * 1e7), int((alt + 1000) * 2), int((alt + 1000) * 2),
                       int((h + 1000) * 2), 0x44, 0x44, 1234, 1, 0)


def system(la, lo):
    return struct.pack('<BBiiHBHHBHIB', 0x42, 0, int(la * 1e7), int(lo * 1e7), 1, 0, 0, 0, 0, 6000, 0, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--seconds', type=float, default=4)
    ap.add_argument('--snr', type=float, default=18)
    ap.add_argument('--offset', type=float, default=0)
    ap.add_argument('--radius', type=float, default=0.04)
    a = ap.parse_args()
    rng = np.random.default_rng(1)
    N = int(a.seconds * 2.4e6)
    rf = 2402e6 - a.offset
    x = (rng.normal(0, .7071, (5, N)) + 1j * rng.normal(0, .7071, (5, N))).astype(np.complex64)
    d = [('1581F4DRONE000000001', (0xC0, 1, 2, 3, 4, 5), 40, 2, 39.0175, -104.8935, 90),
         ('1581F4DRONE000000002', (0xC0, 9, 8, 7, 6, 5), 220, 1, 39.02, -104.89, 270)]
    t, k, up = 0.02, 0, 10
    g = np.exp(-0.5 * (np.arange(-24, 25) / 7.6) ** 2)          # BT 0.5 at 24 samples per bit
    while t < a.seconds - 0.05:
        for i, (sn, mac, brg, typ, la, lo, trk) in enumerate(d):
            m = [basic(sn, typ), location(la, lo, trk, 12.5, 2150, 60), system(la - .001, lo)][k % 3]
            b = np.array(adv(mac, m, k)) * 2.0 - 1
            fs = 2.4e6 * up
            n = int(len(b) * fs / 1e6)
            f = b[np.minimum((np.arange(n) / fs * 1e6).astype(int), len(b) - 1)]
            f = np.convolve(f, g / g.sum(), 'same')
            s = np.exp(2j * np.pi * np.cumsum(f) * 250e3 / fs)[::up]
            n0 = int((t + 0.009 * i) * 2.4e6)
            off = a.offset + 15e3 * (1 - 2 * i)
            s = s * 10 ** (a.snr / 20) * np.exp(2j * np.pi * (off * np.arange(len(s)) / 2.4e6 + rng.random()))
            phi = -2 * np.pi * np.arange(5) / 5
            st = np.exp(2j * np.pi * a.radius * rf / 299792458 * np.cos(np.radians(brg) - phi))
            x[:, n0:n0 + len(s)] += np.outer(st, s)
        t += 0.02
        k += 1
    q = np.empty((N, 5, 2), np.uint8)
    q[..., 0] = np.clip(np.round(x.real.T * 4 + 127.5), 0, 255)
    q[..., 1] = np.clip(np.round(x.imag.T * 4 + 127.5), 0, 255)
    q.tofile(a.out)
    with open(a.out.rsplit('.', 1)[0] + '.json', 'w') as f:
        json.dump({'rate': 2.4e6, 'channels': 5, 'rf_hz': rf, 'radius_m': a.radius,
                   'truth': [{'id': s[0], 'bearing': s[2]} for s in d]}, f)


if __name__ == '__main__':
    main()
