"""Gravity shuttle, reed tips and related indicators on a live drive shaft."""

from math import sqrt

import numpy as np
from extras.axial import dovetail
from extras.solid import box, cyl, link

from .parts import Run, Unit, at, polar, primary, rig, swivel, turn

SLIP = 4.50
TRACK = 8.18


def weight(work):
    # A captured block crosses the wheel. Both end walls are permanent:
    # remounting, removing a web, etc. would defeat the gravity action.
    profile = [(0, 2.46), (0.48, 2.46), (1.55, 3.34), (2.62, 2.46), (3.14, 2.46)]
    guide = box(-10.54, TRACK - 5.22, 10.54, TRACK + 5.22, 3.14)
    guide = guide ^ cyl(14.83, 3.14, n=200)
    pocket = [(-0.1, 2.91)] + [(z, r + 0.45) for z, r in profile] + [(3.30, 2.91)]
    from extras.solid import cut_bore

    cut = at(dovetail(-7.18, 7.18, pocket), 0, TRACK)
    driver = (swivel(r=4.65) + guide) - cut - cut_bore()
    block = at(dovetail(-2.67, 2.67, profile), 0, TRACK)
    block -= cyl(0.94, 3.54, -0.1, 0, TRACK)
    return [rig(work), driver, block]


def on_track(t, x):
    return primary(t) + [(t, *polar(x, t), 0)]


def transit(t, mode=0):
    if mode == 3:
        return on_track(180, t)
    # Gravity selects a stop, not an instantaneous speed. Separate
    # sweeps cover BOTH stops and the full free stroke at horizontal.
    return on_track(0, t) if mode == 2 else on_track(t, SLIP if mode else -SLIP)


REEDS = [(1, 12.33), (-1, 10.75)]
RADIUS = 8.81
PLUCK = 1.29
BEAD = 0.82
NOTE = 10.15


def plucker(work):
    posts = [(s * length, s * 15.98) for s, length in REEDS]
    extra = "".join(
        f"intersection(){{ spindle({x},{y},2); translate([-23,{7.15 if y > 0 else -30.15},-.2]) cube([46,23,25]); }}"
        for x, y in posts
    )
    body = rig(
        work,
        extra=extra,
        arms=[[(0, 0), (s * 5, s * 12.50), (s * length, s * 15.98)] for s, length in REEDS],
    )
    for s, length in REEDS:
        strip = box(-0.55, 11.18, length + 0.22, 12.22, 3.0)
        strip += cyl(BEAD, 3.0, 0, 0, NOTE)
        strip += box(-0.64, NOTE, 0.64, 11.77, 3.0)
        strip += box(length - 1.03, 11.33, length + 0.8, 16.07, 3.0)
        body += turn(strip, 0 if s == 1 else 180)
    pick = swivel() + link((4.54, 0), (RADIUS, 0), PLUCK, 3.14)
    from extras.solid import cut_bore

    return [body, pick - cut_bore()]


def bend(vertices, values):
    # Only the low free portions flex. End caps and upper supports
    # stay rigid. A finite cantilever model is not an acoustic model.
    dest = vertices.copy()
    x, y, z = vertices.T
    for (s, length), delta in zip(REEDS, values):
        u = np.clip((length - 2.48 - s * x) / (length - 3.22), 0, 1)
        mask = (s * y > 9) & (s * x > -1) & (z < 3.12)
        dest[mask, 1] += s * delta * (0.5 * u * u * (3 - u))[mask]
    return dest


def pluck(t):
    x, y = polar(RADIUS, t)
    limit = PLUCK + BEAD + 0.03
    if abs(x) >= limit:
        return (0.0, 0.0)
    return tuple(max(0.0, s * y + sqrt(limit**2 - x * x) - NOTE) for s, _ in REEDS)


def straight(t, mode=0):
    return primary(t)


SIGNALS = [
    Unit(
        "L22",
        "captive-gravity-shuttle",
        weight,
        transit,
        runs=(
            Run("left"),
            Run("right", mode=1),
            Run("free-stroke-mm", -SLIP, SLIP, 0.05, 2),
            Run("back-mm", -SLIP, SLIP, 0.05, 3),
        ),
    ),
    Unit("L23", "alternating-plucked-reeds", plucker, straight, runs=(Run(increment=0.25),)),
]
