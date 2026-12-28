"""Two independent drive inputs, with exact cancellation at equal speed."""

from math import acos, cos, pi, sin, tan

import numpy as np
from extras.law import spin
from extras.solid import cut_bore, cyl, g, solid, top

from .parts import Run, Unit, at, gear, polar, primary, rig, rot, tooth_rotor

SHAFT = 20.78
MODULE = 0.776
ORBIT = 10.5 * MODULE


def teeth(n):
    # Adapted from capsule/pip/advanced.py. The pitch circles must leave
    # room for a separate 34T external tooth band on the 28T annulus.
    internal = n == 28
    r = n * MODULE / 2
    rb = r * cos(g.PA)
    low, high = (
        (r - 0.68 * MODULE, r + 1.31 * MODULE)
        if internal
        else (r - 1.32 * MODULE, r + 0.79 * MODULE)
    )

    def inv(x):
        u = acos(rb / max(x, rb))
        return tan(u) - u

    points = []
    for i in range(n):
        for s in (-1, 1):
            flank = [low] + [max(low, rb) + (high - max(low, rb)) * j / 7 for j in range(1, 8)]
            for x in flank[::-s]:
                w = (
                    pi / (2 * n)
                    + (0.205 if internal else -0.201) / r
                    + inv(r)
                    - inv(x)
                    + (0.01 if x == low else 0)
                )
                a = 2 * pi * i / n + s * w
                points.append((x * cos(a), x * sin(a)))
    return np.array(points)


def herringbone(n):
    z = np.linspace(0, 3.44, 9)
    rings = [(h, teeth(n)) for h in z]
    if n == 28:
        v, f = g.solid([(0, 12.40), (3.44, 12.40)], rings, False)
    else:
        v, f = g.solid(rings, [(0, 1), (3.44, 1)], False)
    r = np.hypot(*v[:, :2].T)
    active = r < 12.25 if n == 28 else r > 1.20
    p = v[active, :]
    a = (1 if n == 14 else -1) * np.minimum(p[:, 2], 3.44 - p[:, 2]) * 0.66 / (n * MODULE / 2)
    v[active, 0] = p[:, 0] * np.cos(a) - p[:, 1] * np.sin(a)
    v[active, 1] = p[:, 0] * np.sin(a) + p[:, 1] * np.cos(a)
    return solid((v, f))


def makeup(work):
    pinion = (herringbone(14) + top(3.40, 4.25)) - cut_bore()
    second = at(tooth_rotor(17, 34, 180 + 180 / 17, SHAFT), SHAFT)
    rim = gear(34, 17, d=SHAFT, height=3.44) - cyl(12.23, 3.8, -0.1, n=180)
    annulus = herringbone(28) + rim
    moon = herringbone(7)
    return [rig(work, SHAFT, "twin"), pinion, second, annulus] + [
        at(moon, *polar(ORBIT, a)) for a in (0, 120, 240)
    ]


def relative(a, b):
    # External mesh at the right makes the rotating ring run at -b/2.
    # Willis: 14(a-c)+28(-b/2-c)=0. Relative tooth speed fixes spin.
    c = (a - b) / 3
    p = c - 2 * (a - c)
    positions = primary(a) + [rot(b, SHAFT), rot(-b / 2)]
    for offset in [0, 120, 240]:
        node = polar(ORBIT, offset)
        positions.append(spin(p, node, polar(ORBIT, c + offset) - node))
    return positions


def differential(t, mode=0):
    return relative(*[(t, t), (t, 0), (0, t), (t, -t)][mode])


DIFF = Unit(
    "L16",
    "subtracting-planetary",
    makeup,
    differential,
    "twin",
    SHAFT,
    tuple(
        Run(label, 0, 360, 0.75, i)
        for i, label in enumerate(("equal", "sun", "annulus", "opposite"))
    ),
)
