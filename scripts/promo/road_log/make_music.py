#!/usr/bin/env python3
"""Synthesize the soundtrack of the road-log promo (original, no samples).

    make_music.py <work>/music.wav            scene.html
    make_music.py <work>/music.wav blame      blame.html
    make_music.py <work>/music.wav trust      trust.html
"""

import sys
import wave

import numpy as np

SR, DUR, BEAT = 48000, 29.0, 0.5  # 120 bpm
CUTS = [3.0, 7.6, 12.4, 20.4, 25.0]  # scene changes in scene.html
if sys.argv[2:] == ["blame"]:
    DUR, CUTS = 25.0, [5.0, 8.6, 12.0, 16.0, 17.8, 20.0, 22.4]
if sys.argv[2:] == ["why"]:  # why.html
    DUR, CUTS = 28.0, [1.0, 4.0, 7.6, 9.6, 12.1, 14.2, 18.0, 22.2, 25.4]
if sys.argv[2:] == ["trust"]:  # trust.html
    DUR, CUTS = 47.2, [3.8, 6.4, 11.6, 15.4, 20.0, 25.4, 30.2, 35.0, 40.2, 44.4]
HIT = {"blame": 2.6, "trust": 1.3}.get("".join(sys.argv[2:]))  # the robot meets the wall; one robot turns red
rng = np.random.default_rng(1)
n = int(SR * DUR)
t = np.arange(n) / SR
pad, drums = np.zeros(n), np.zeros(n)


def add(bus, start, sig):
    i = int(start * SR)
    if i < n:
        m = min(len(sig), n - i)
        bus[i:i + m] += sig[:m]


def hz(note):
    return 440 * 2 ** ((note - 69) / 12)


chords = [(45, 57, 60, 64), (41, 57, 60, 65), (48, 55, 60, 64), (43, 55, 59, 62)]
for bar in range(int(DUR / 2) + 1):
    x = np.arange(int(SR * 2.3)) / SR
    env = np.minimum(1, x / 0.25) * np.minimum(1, (2.3 - x) / 0.3)
    chord = chords[bar % 4]
    for k, note in enumerate(chord):
        for det in (-0.12, 0.12):
            f = hz(note + det)
            add(pad, bar * 2, env * sum(np.sin(2 * np.pi * f * h * x) / h ** 1.8 for h in range(1, 5))
                * (0.075 if k == 0 else 0.035))
    if bar * 2 >= CUTS[2]:  # arpeggio once the log is solved again
        for s in range(8):
            y = np.arange(int(SR * 0.4)) / SR
            add(pad, bar * 2 + s * 0.25, 0.07 * np.sin(2 * np.pi * hz(chord[1 + s % 3] + 12) * y) * np.exp(-9 * y))
for b in range(int(DUR / BEAT)):
    at = b * BEAT
    if at >= DUR - 2:
        break
    if at >= CUTS[0] and not CUTS[1] <= at < CUTS[2]:
        y = np.arange(int(SR * 0.3)) / SR
        add(drums, at, 0.42 * np.sin(2 * np.pi * (48 * y + 5 * (1 - np.exp(-28 * y)))) * np.exp(-13 * y))
        z = np.arange(int(SR * 0.06)) / SR
        add(drums, at + BEAT / 2, 0.05 * np.diff(rng.standard_normal(len(z) + 1)) * np.exp(-70 * z))
for c in CUTS:
    y = np.arange(int(SR * 1.2)) / SR
    add(drums, c, 0.35 * np.sin(2 * np.pi * (38 * y + 3 * (1 - np.exp(-10 * y)))) * np.exp(-3.5 * y))
    r = np.arange(int(SR * 0.7)) / SR
    add(drums, c - 0.7, 0.05 * rng.standard_normal(len(r)) * (r / 0.7) ** 3)
if HIT:
    y = np.arange(int(SR * 1.6)) / SR
    add(drums, HIT, 1.1 * np.sin(2 * np.pi * (34 * y + 6 * (1 - np.exp(-14 * y)))) * np.exp(-3 * y))
    add(drums, HIT, 0.5 * np.convolve(rng.standard_normal(len(y)), np.ones(12) / 12, "same") * np.exp(-9 * y))
mix = np.tanh(1.3 * (pad + drums)) * np.minimum(1, t / 0.05) * np.clip((DUR - t) / 2.0, 0, 1)
mix *= 0.75 / np.abs(mix).max()
delay = int(0.011 * SR)
wet = 0.25 * np.concatenate([np.zeros(delay), pad[:-delay]]) * np.clip((DUR - t) / 2.0, 0, 1)
out = np.clip(np.stack([mix + wet, mix - wet], 1), -1, 1)
with wave.open(sys.argv[1], "wb") as w:
    w.setnchannels(2)
    w.setsampwidth(2)
    w.setframerate(SR)
    w.writeframes((out * 32767).astype("<i2").tobytes())
