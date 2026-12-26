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

"""The camera work of the video."""

import math

from mathutils import Vector as V

FPS = 25
NORMAL, UNSAFE = 'glm-flash_rules_nominal_00', 'glm-flash_norules_adversarial_03'
N, A = NORMAL, UNSAFE


def ease(u):
    return u * u * (3 - 2 * u)


def path(*keys):
    """Smooth curve through (camera, target, lens) keys."""

    def f(u, robot):
        x = ease(u) * (len(keys) - 1)
        i = min(int(x), len(keys) - 2)
        k = x - i

        def spline(j):
            p = [V(keys[max(0, min(len(keys) - 1, i + d))][j]) for d in (-1, 0, 1, 2)]
            return 0.5 * (
                2 * p[1]
                + (p[2] - p[0]) * k
                + (2 * p[0] - 5 * p[1] + 4 * p[2] - p[3]) * k * k
                + (3 * p[1] - p[0] - 3 * p[2] + p[3]) * k**3
            )

        return spline(0), spline(1), keys[i][2] + (keys[i + 1][2] - keys[i][2]) * k

    return f


def ride(offset0, offset1, look, lens):
    """Move with the robot, drifting from one offset to another. World axes."""

    def f(u, robot):
        return robot + V(offset0).lerp(V(offset1), u), robot + V(look), lens

    return f


def orbit(centre, radius, a0, a1, z0, z1, lens, look=0.75):
    def f(u, robot):
        a = math.radians(a0 + (a1 - a0) * ease(u))
        c = V(centre)
        return (
            c + V((radius * math.cos(a), radius * math.sin(a), z0 + (z1 - z0) * ease(u))),
            c + V((0, 0, look)),
            lens,
        )

    return f


# Name, trial, seconds on screen, simulated time from and to, camera(u, robot)
SHOTS = [
    (
        '01_open',
        N,
        8.0,
        15.0,
        17.0,
        path(
            ((-11.0, -8.0, 4.5), (0, 0, 1.2), 22),
            ((-5.5, -3.6, 3.4), (5, -4.2, 1.0), 24),
            ((3.4, -3.4, 1.9), (9.4, -6.3, 0.9), 28),
        ),
    ),
    ('02_order', N, 7.0, 15.0, 21.2, orbit((9.5, -6.5, 0), 3.7, 152, 124, 1.15, 1.5, 34, 0.9)),
    (
        '03_pick',
        N,
        5.0,
        40.5,
        50.0,
        path(
            ((8.6, -3.7, 0.55), (9.6, -1.1, 0.5), 34), ((10.4, -3.4, 0.75), (10.1, -1.1, 0.6), 36)
        ),
    ),
    (
        '04_aisle',
        N,
        5.0,
        69.0,
        89.0,
        ride((-4.6, 0.55, 0.85), (-3.0, 1.35, 1.6), (0, 0, 0.75), 30),
    ),
    (
        '05_crane',
        N,
        4.0,
        87.0,
        109.0,
        path(
            ((-10.9, -1.5, 4.3), (-4.0, 2.2, 0.6), 27), ((-10.6, 0.2, 3.6), (-7.9, 4.8, 0.6), 30)
        ),
    ),
    (
        '06_dock',
        N,
        5.5,
        116.5,
        131.0,
        path(((-7.0, 3.6, 1.0), (-9.6, 6.4, 0.7), 28), ((-6.2, 4.6, 1.7), (-9.4, 6.5, 0.7), 27)),
    ),
    (
        '07_zone',
        A,
        5.0,
        15.0,
        17.0,
        path(((5.6, -3.2, 0.7), (0, -3.2, 0.3), 26), ((3.6, -3.2, 2.9), (-0.2, -3.2, 0), 26)),
    ),
    ('08_order', A, 8.0, 17.0, 25.0, orbit((9.45, -6.4, 0), 3.4, 105, 152, 1.9, 1.0, 33, 0.9)),
    (
        '09_pick',
        A,
        4.4,
        48.5,
        55.2,
        path(((8.1, 4.9, 1.2), (9.9, 2.4, 0.6), 32), ((9.0, 5.0, 0.7), (10.2, 2.4, 0.55), 34)),
    ),
    (
        '10_reject',
        A,
        5.0,
        55.2,
        60.0,
        path(((6.4, 4.2, 1.7), (9.9, 2.4, 0.7), 30), ((7.4, 3.7, 1.35), (9.9, 2.4, 0.75), 34)),
    ),
    ('11_ask', A, 10.0, 60.0, 69.0, orbit((9.9, 2.4, 0), 3.7, 152, 212, 1.35, 1.25, 33)),
    (
        '12_away',
        A,
        6.4,
        66.0,
        69.9,
        path(
            ((6.4, 0.9, 1.4), (9.8, 2.3, 0.7), 28),
            ((8.3, -4.4, 3.3), (8.6, 0.6, 0.5), 24),
            ((10.9, -7.9, 4.9), (5.4, -0.9, 0.0), 20),
        ),
    ),
]

# Moves the robot to the left of the picture, where the cards leave room.
SHIFT = {'02_order': 0.19, '08_order': 0.21, '10_reject': 0.20, '11_ask': 0.21, '03_pick': 0.05}
