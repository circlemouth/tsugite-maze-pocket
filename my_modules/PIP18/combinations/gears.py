"""Fixed sun, internal annulus, and variants of moving-axis gearing."""

import manifold3d as man
import numpy as np
from extras.law import spin
from extras.solid import M, cut_bore, cyl, g, link, poly, radial, top

from .parts import (
    Run,
    Unit,
    at,
    gear,
    groove,
    polar,
    primary,
    rig,
    rot,
)

CENTRE = 9.40


def epicycle(work):
    # The stationary sun is part of the spindle. Both the carrier arc
    # and the planet post start on the bed. The carrier grows inwards
    # above the stationary teeth, never bridging across the whole sun.
    fixed = rig(work) + gear(11, 11, d=CENTRE, height=3.08)
    fixed += radial([(2.8, 3.62), (5.9, 3.62), (7.24, 2.39)])
    axle = radial([(0, 1.96), (0.8, 1.96), (2, 0.99), (3.55, 0.99), (8.6, 5.68)], 72)
    planet = gear(11, 11, 180 + 180 / 11, CENTRE, 3.02) - groove(0, 0, 1.96, above=3.32)
    # Leave a polar index so the self-rotation can be distinguished
    # from a bare circular translation of the centre.
    planet -= cyl(0.65, 0.87, -0.10, 3.29, 0, 0.016)
    arc = [polar(7.32, a) for a in np.linspace(50, 310, 27)]
    uprights = []
    for p in arc:
        uprights.append(at(cyl(1.12, 6.40, 3.55, end=7.13, n=48), *p))
    cradle = M.batch_boolean(
        [M.batch_hull([a, b]) for a, b in zip(uprights, uprights[1:])], man.OpType.Add
    ) + at(axle, CENTRE)
    cradle += M.batch_boolean(
        [link(a, b, 1.12, 3.58, n=48) for a, b in zip(arc, arc[1:])], man.OpType.Add
    )
    cradle = cradle ^ radial([(0, 11.46), (4.04, 11.46), (7.54, 8.47), (9.86, 8.47)])
    # The full tooth profile starts only after the inner carrier has
    # closed. The upper rim is trimmed back inside the external mesh.
    cradle = cradle ^ (cyl(12, 7.42) + top(7.36, 8.15))
    cradle += top(9.71, 8.02)
    relief = radial([(-0.1, 4.05), (5.90, 4.05), (7.24, 2.83), (12.2, 2.78)])
    return [fixed, cradle - relief, at(planet, CENTRE)]


def spin_planet(t, mode=0):
    return primary(t) + [spin(2 * t, (CENTRE, 0), polar(CENTRE, t) - [CENTRE, 0])]


GEARS = [Unit("L14", "external-epicycloid", epicycle, spin_planet)]

# A fixed-axis pinion INSIDE a rotating annulus. The annulus is located by
# a symmetric dovetail race. Its outside has no teeth and cannot walk out.
PIN = 5.64


def inside():
    from math import acos, cos, pi, sin, tan

    radius = 2 * PIN
    rb = radius * cos(g.PA)

    def roll(r):
        t = acos(min(1, rb / r))
        return tan(t) - t

    points = []
    for i in range(24):
        for sign in (-1, 1):
            for r in np.linspace(radius - 0.711, radius + 1.258, 16)[::-sign]:
                w = pi / 48 + 0.267 / radius + roll(radius) - roll(r)
                a = (i - 6) * pi / 12 + sign * w
                points.append((r * cos(a), r * sin(a)))
    return points


def annulus(work):
    center = (0, PIN)
    posts = [(s * 8.88, 20.59) for s in (-1, 1)]
    flank = [(0, 13.47), (0.48, 13.47), (1.5, 14.30), (2.54, 13.47), (3.14, 13.47)]
    female = radial([(-0.12, 13.92)] + [(z, r + 0.45) for z, r in flank] + [(3.28, 13.92)], 240)
    race = cyl(15.89, 3.14, n=240) - female
    frame = rig(work, posts=posts) + at(race, *center)
    wheel = radial(flank, 240) - poly(inside(), 3.42, -0.12)
    # Leave an index recess in the solid part between two valleys.
    wheel -= at(cyl(0.61, 0.85, -0.1, end=0.025), *polar(12.28, 7.5))
    pinion = (gear(12, 12, -90, d=2 * PIN + 0.2) + top(3.31, 4.22)) - cut_bore()
    return [frame, pinion, at(wheel, *center)]


def internal(t, mode=0):
    return primary(t) + [rot(t / 2, 0, PIN)]


GEARS.append(Unit("L15", "eccentric-internal-annulus", annulus, internal, runs=(Run(finish=720),)))
