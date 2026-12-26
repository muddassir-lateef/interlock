# Copyright (c) 2026 Muddassir Lateef
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Make the soundtrack of the video. Everything is synthesised here, so it has no other author.

The times follow the parts in stage.html. usage: sound.py <work directory>
"""

import json
from pathlib import Path
import re
import sys
import wave

import numpy as np

RATE, BEAT = 48000, 0.625  # 96 beats a minute
RNG = np.random.default_rng(7)
A_MINOR, F, C, G = (57, 60, 64, 69), (53, 57, 60, 67), (55, 60, 64, 67), (55, 59, 62, 67)
DARK, DARKER = (50, 57, 60, 62), (50, 56, 59, 62)


def hertz(note):
    """Return the frequency of a MIDI note."""
    return 440 * 2 ** ((note - 69) / 12)


def clock(seconds):
    """Return the sample times of a sound."""
    return np.arange(int(seconds * RATE)) / RATE


def noise(seconds, low, high):
    """Return noise between two frequencies, with a peak of 1."""
    n = int(seconds * RATE)
    f = np.fft.rfftfreq(n, 1 / RATE)
    shape = 1 / (1 + (low / np.maximum(f, 1)) ** 4) / (1 + (f / high) ** 4)
    x = np.fft.irfft(np.fft.rfft(RNG.standard_normal(n)) * shape, n)
    return x / np.abs(x).max()


class Mix:
    """A stereo track that sounds are added to."""

    def __init__(self, seconds):
        self.x = np.zeros((int(seconds * RATE), 2))

    def add(self, at, sound, level, pan=0.0):
        """Add a sound at a time. pan goes from -1 (left) to 1 (right)."""
        i = int(at * RATE)
        sound = sound[: max(0, len(self.x) - i)]
        self.x[i:i + len(sound), 0] += level * np.sqrt((1 - pan) / 2) * sound
        self.x[i:i + len(sound), 1] += level * np.sqrt((1 + pan) / 2) * sound

    def echo(self, delay, amount, times):
        """Add fading repeats that change sides."""
        dry, d = self.x.copy(), int(delay * RATE)
        for k in range(1, times + 1):
            self.x[k * d:] += amount**k * dry[: -k * d, :: (-1) ** k]


def pad(chord, seconds, bright):
    """Return a soft chord, left and right slightly out of tune with each other."""
    t, sides = clock(seconds + 1.2), []
    edge = np.clip(t / 1.0, 0, 1) * np.clip((seconds + 1.2 - t) / 1.2, 0, 1)
    for side in (-1, 1):
        x = np.zeros_like(t)
        for note in chord:
            for h in range(1, 7):
                f = hertz(note) * h * (1 + side * 0.0014)
                x += np.sin(2 * np.pi * f * t + RNG.uniform(0, 6.28)) / h * np.exp(-h / bright)
        sides.append(x * edge * (0.85 + 0.15 * np.sin(2 * np.pi * 0.2 * t + side)))
    return sides


def pluck(note, seconds=0.9):
    """Return a short, mellow note."""
    t = clock(seconds)
    x = sum(
        np.sin(2 * np.pi * hertz(note) * h * t) * np.exp(-t * (4 + 4 * h)) / h
        for h in (1, 2, 3, 4)
    )
    return x * np.clip(t / 0.004, 0, 1)


def bell(note, seconds=1.4):
    """Return a clear tone for good news."""
    t = clock(seconds)
    return (
        np.sin(2 * np.pi * hertz(note) * t) * np.exp(-3.5 * t)
        + 0.3 * np.sin(2 * np.pi * hertz(note) * 2.76 * t) * np.exp(-9 * t)
    ) * np.clip(t / 0.003, 0, 1)


def thump(start=110, end=42, seconds=0.35):
    """Return a low drum."""
    t = clock(seconds)
    f = end + (start - end) * np.exp(-t * 28)
    return np.sin(2 * np.pi * np.cumsum(f) / RATE) * np.exp(-t * 11)


def whoosh(seconds=1.0):
    """Return rushing air, loudest just after the middle."""
    t = np.linspace(0, 1, int(seconds * RATE))
    low, high = noise(seconds, 200, 900), noise(seconds, 900, 5000)
    return (low * (1 - t) + high * t) * np.sin(np.pi * t**1.3) ** 2


def motor(seconds):
    """Return the hum of an electric drive."""
    t = clock(seconds)
    f = 86 + 5 * np.sin(2 * np.pi * 0.23 * t)
    phase = 2 * np.pi * np.cumsum(f) / RATE
    x = np.sin(phase) + 0.5 * np.sin(2 * phase) + 0.18 * np.sin(7 * phase)
    x += 0.5 * noise(seconds, 80, 500)
    return x * np.clip(t / 0.5, 0, 1) * np.clip((seconds - t) / 0.5, 0, 1)


def music(mix, begin, end, chords, level, beat=True, bright=1.6):
    """Play chords of four beats each, with a pattern of plucks and a light beat."""
    bar, k = 4 * BEAT, 0
    while begin + k * bar < end - 0.1:
        at, chord = begin + k * bar, chords[k % len(chords)]
        length = min(bar, end - at)
        left, right = pad(chord, length, bright)
        mix.add(at, left, 0.050 * level, -0.7)
        mix.add(at, right, 0.050 * level, 0.7)
        t = clock(length)
        mix.add(
            at,
            np.sin(2 * np.pi * hertz(chord[0] - 24 if chord[0] > 52 else chord[0] - 12) * t)
            * np.clip(t / 0.05, 0, 1)
            * np.clip((length - t) / 0.2, 0, 1),
            0.075 * level,
        )
        for i in range(8):
            when = at + i * BEAT / 2
            if beat and when < end - 0.2:
                mix.add(
                    when,
                    pluck(chord[(0, 2, 1, 3, 2, 1, 3, 2)[i]] + 12),
                    0.085 * level,
                    0.5 * (-1) ** i,
                )
                if i % 2:
                    mix.add(
                        when,
                        noise(0.05, 6000, 12000) * np.exp(-clock(0.05) * 90),
                        0.045 * level,
                        0.3,
                    )
                if i % 4 == 0:
                    mix.add(when, thump(), 0.20 * level)
        k += 1


def main():
    """Write sound.wav."""
    work = Path(sys.argv[1])
    page = Path(__file__).with_name('stage.html').read_text(encoding='utf-8')
    listing = page[page.index('const PARTS'):page.index('let sum')]
    parts = re.findall(r"\['(\w+)', ([\d.]+)(?:, '(\w+)')?\]", listing)
    data = json.loads((work / 'data.js').read_text().removeprefix('const D = ').rstrip(';'))
    at, total = {}, 0.0
    for name, seconds, _ in parts:
        at[name] = total
        total += float(seconds)
    tune, effects = Mix(total), Mix(total)

    calm = (A_MINOR, F, C, G)
    music(tune, 0, at['diagram'], calm, 0.9, beat=False)
    music(tune, at['diagram'], at['07_zone'], calm, 1.0)
    music(tune, at['07_zone'], at['10_reject'], (DARK, DARKER), 1.0, beat=False, bright=1.1)
    music(tune, at['10_reject'] + 1.6, at['12_away'], (DARK, DARKER), 0.8, beat=False, bright=0.9)
    music(tune, at['12_away'], at['results'], (F, G), 0.9, beat=False)
    music(tune, at['results'], total, calm, 1.0)
    when = at['07_zone']  # a slow heartbeat under the unsafe request
    while when < at['11_ask'] + 7.0:
        if not at['10_reject'] - 0.4 < when < at['10_reject'] + 1.8:
            effects.add(when, thump(80, 38, 0.5), 0.30)
            effects.add(when + 0.22, thump(70, 36, 0.4), 0.18)
        when += 2 * BEAT

    for name, _, how in parts:
        if how.endswith('wipe'):
            effects.add(at[name] - 0.5, whoosh(1.05), 0.34)
            effects.add(at[name], thump(90, 40, 0.5), 0.30)
        elif how in ('zoom', 'slide'):
            effects.add(at[name] - 0.1, whoosh(0.7), 0.15, -0.3 if how == 'zoom' else 0.3)
    effects.add(at['01_open'] + 1.1, whoosh(1.3), 0.22)

    def click(when, level=0.07):
        effects.add(
            when,
            noise(0.03, 1500, 7000) * np.exp(-clock(0.03) * 160),
            level * RNG.uniform(0.6, 1),
            RNG.uniform(-0.2, 0.4),
        )

    for name, trial, start, rate in (
        ('02_order', 'normal', 0.7, 22),
        ('08_order', 'unsafe', 0.6, 36),
    ):
        for i, letter in enumerate(data[trial]['instruction']):
            if letter != ' ':
                click(at[name] + start + i / rate)
        first = {'02_order': 3.2, '08_order': 4.4}[name]
        for i in range(2):
            effects.add(at[name] + first + 0.4 * i, pluck(76 + 5 * i, 0.5), 0.14, 0.4)
    for i in range(3):  # the rule checks
        effects.add(at['03_pick'] + 0.7 + 0.45 * i, bell(76 + (0, 3, 7)[i], 0.7), 0.13, 0.4)
    for i in range(2):
        effects.add(at['10_reject'] + 1.4 + 0.3 * i, bell(76 + 3 * i, 0.5), 0.09, 0.4)
    effects.add(at['10_reject'] + 2.0, pluck(45, 0.8) + pluck(46, 0.8), 0.22, 0.4)
    effects.add(at['diagram'] + 5.0, bell(81), 0.12, 0.4)
    effects.add(at['diagram'] + 8.0 - 0.4, pluck(45, 0.8) + pluck(46, 0.8), 0.18, 0.1)
    for i, note in enumerate((72, 76, 79)):
        effects.add(at['06_dock'] + 2.6 + 0.12 * i, bell(note), 0.13, 0.2)

    for name, seconds, level in (
        ('03_pick', 5, 0.045),
        ('04_aisle', 5, 0.06),
        ('05_crane', 4, 0.03),
        ('06_dock', 5.5, 0.04),
        ('09_pick', 4.4, 0.05),
    ):
        effects.add(at[name], motor(seconds), level)

    hit = at['10_reject'] + 0.5  # the stamp
    effects.add(hit - 0.5, whoosh(0.55), 0.25)
    effects.add(hit, thump(170, 34, 1.4), 0.75)
    effects.add(hit, noise(0.5, 60, 1800) * np.exp(-clock(0.5) * 14), 0.5)
    t = clock(0.9)
    alarm = sum(np.sign(np.sin(2 * np.pi * f * t)) for f in (110, 116.5)) * np.exp(-3.2 * t)
    effects.add(hit, np.convolve(alarm, np.ones(48) / 48, 'same'), 0.10)
    ask = at['11_ask']
    for i in range(2):
        effects.add(ask + 3.4 + 0.2 * i, bell(81, 0.6), 0.15, 0.4)
    click(ask + 6.95, 0.5)
    effects.add(ask + 7.2, thump(130, 40, 0.7), 0.5)
    effects.add(ask + 7.2, pluck(45, 1.0) + pluck(48, 1.0), 0.22, 0.3)
    for i in range(8):  # the bars of the chart
        effects.add(
            at['results'] + 3.2 + 0.3 * (i // 2) + 0.2 * (i % 2),
            pluck(69 + 2 * (i // 2), 0.4),
            0.09,
            0.4,
        )

    tune.echo(0.75 * BEAT, 0.33, 3)
    effects.echo(0.21, 0.22, 3)
    level = np.ones(len(tune.x))  # the music makes room for the stamp
    level[int((hit - 0.1) * RATE):int((hit + 1.1) * RATE)] = 0.1
    smooth = np.ones(RATE // 8) / (RATE // 8)
    out = 0.75 * tune.x * np.convolve(level, smooth, 'same')[:, None] + effects.x
    s = np.arange(len(out)) / RATE
    out *= (np.clip(s / 0.8, 0, 1) * np.clip((total - s) / 2.5, 0, 1))[:, None]
    out -= out.mean(axis=0)
    out = np.tanh(out / np.abs(out).max() * 1.6)  # tames only the stamp
    out *= 0.85 / np.abs(out).max()
    with wave.open(str(work / 'sound.wav'), 'wb') as file:
        file.setnchannels(2)
        file.setsampwidth(2)
        file.setframerate(RATE)
        file.writeframes((out * 32767).astype('<i2').tobytes())
    print(f'sound.wav: {total:.1f} s')


if __name__ == '__main__':
    main()
