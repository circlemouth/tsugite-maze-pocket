"""A five-link lifting joint and a mechanical high selector."""

from math import acos, cos, degrees, radians, sin, sqrt

import numpy as np
from extras.law import spin
from extras.solid import M, box, crank, cut_bore, cyl, link, pinhole, radial, top

from .parts import (
    D,
    Run,
    Unit,
    at,
    polar,
    post_hole,
    primary,
    rig,
    rot,
    shift,
    swivel,
    turn,
)

BASE = 8.55
LENGTH = 12.45
OPEN = degrees(acos(9 / LENGTH))
SUMMIT = BASE + sqrt(LENGTH**2 - 81)


def roof(work):
    def input_gear(phase):
        return (cyl(4.43, 3.43) + top(3.40, 4.41, phase) + crank(90, BASE)) - cut_bore()

    socket = cyl(3.52, 3.0)
    left = (socket + link((0, 0), (LENGTH - 5.96, 0), 1.54, 3.0)) - pinhole()
    # The top joint has a closed eye, not a C-slot. One support grows
    # from its trunnion and the other from the arm. They meet above it.
    pivot = radial([(0, 2.10), (0.8, 2.10), (2, 1.08), (3.54, 1.08), (4.3, 1.80), (6.4, 1.80)])
    left += at(pivot, LENGTH)
    for x1, x2, r in [(LENGTH, LENGTH - 3.0, 1.07), (LENGTH - 5.96, LENGTH - 3.0, 1.47)]:
        if x1 != LENGTH:
            left += cyl(r, 3.78, 0, x1)
        left += M.batch_hull([cyl(r, 0.40, 3.49, x1), cyl(r, 0.86, 6.69, x2)])
    right = socket + link((0, 0), (LENGTH, 0), 1.56, 3.0) + cyl(3.81, 3.0, 0, LENGTH)
    from .parts import groove

    right = right - pinhole() - groove(LENGTH, 0, 2.10)
    return [
        rig(work, 18, "forward"),
        input_gear(0),
        at(input_gear(11.25), 18),
        at(turn(left, OPEN), 0, BASE),
        at(turn(right, 180 - OPEN), 18, BASE),
    ]


def lift(t, mode=0):
    spread = BASE * sin(radians(t))
    dy = BASE * (cos(radians(t)) - 1)
    a = degrees(acos((9 + spread) / LENGTH)) - OPEN
    return primary(t) + [
        rot(-t, 18),
        spin(a, (0, BASE), (-spread, dy)),
        spin(-a, (18, BASE), (spread, dy)),
    ]


LINKS = [
    Unit(
        "L19",
        "five-bar-jack",
        roof,
        lift,
        "forward",
        18,
        (Run("arc", -15.25, 15.25, 0.125),),
        11.25,
    )
]


# A common flat follower compares the two eccentric heights. Upright in
# the catalog view, gravity acts in print +Y, i.e. towards the shafts.
RISE = 2.04
RAD = 6.68
GUIDE = 14.80
SETTLE = 0.43


def maximum(work):
    posts = [(x, -GUIDE) for x in (0, D)]
    # Broad cams. There is a small printing gap below the follower.
    cam = (cyl(RAD, 3.56, 0, RISE) + top(3.53, 4.44)) - cut_bore()
    girder = box(-4.4, -9.32, D + 4.4, -RAD - 0.46, 3.02)
    for x, y in posts:
        girder += link((x, y - SETTLE - RISE), (x, y + RISE), 4.36, 3.02)
        girder -= post_hole(x, y - SETTLE, RISE + 0.04, 90)
    girder += box(8, -12, 12, -9, 3.02)
    return [rig(work, D, "twin", posts, arms=[[(0, 0), (D, 0), *posts]]), cam, at(cam, D), girder]


def higher(a, b):
    y = RISE * min(sin(radians(a)), sin(radians(b)))
    return primary(a) + [rot(b, D), shift(y=y + SETTLE)]


def select_high(t, mode=0):
    if mode == 3:
        return primary(0) + [shift(), shift(y=t)]
    return higher(t, [t, -t, 90][mode])


LINKS.append(
    Unit(
        "L20",
        "gravity-maximum-of-two",
        maximum,
        select_high,
        "twin",
        D,
        (
            Run("same"),
            Run("opposite", mode=1),
            Run("solo", mode=2),
            Run("settle-mm", 0, SETTLE, 0.02, 3),
        ),
    )
)


# Peg-wheel deadbeat demonstration. The right shaft is the hand-set
# anchor. Half a pitch passes when the opposite pallet is admitted.
TILT = 6.50
WHEEL = 9.60
PAL = 1.04
PIN = 1.06
LOCK = 45 - degrees(2 * np.arcsin((PAL + PIN) / (2 * WHEEL)))


def escapement(work):
    from extras.solid import g

    wheel = swivel()
    for k in range(6):
        a = LOCK - 5.28 + k * 60
        wheel += link(polar(3.96, a), polar(WHEEL, a), PIN, 3.04)
    pallets = swivel(D)
    for s in (-1, 1):

        def back(p):
            return g.turn(np.array(p) - [D, 0], -s * TILT) + [D, 0]

        arm = [
            back(polar(WHEEL, s * 45)),
            back(polar(13.26, s * 45)),
            back((15.55, s * 8.6)),
            back((D - 2.05, s * 3.11)),
        ]
        for x, y in zip(arm, arm[1:]):
            pallets += link(x, y, PAL, 3.05)
    return [rig(work, D, "twin"), wheel - cut_bore(), pallets - at(cut_bore(), D)]


def step(t, mode=0):
    # First position the anchor, bring a peg to just before the stop.
    # Alternate anchor changes with 30 degree moves of the drive.
    if mode == 1:
        a, b = 0, t
    elif mode == 2:
        a, b = t, TILT
    else:
        i = int(t // 2)
        f = t - 2 * i
        a = 5 + 30 * (i + max(f - 1, 0))
        b = (-1) ** i * TILT * (1 - 2 * min(f, 1))
    return primary(a) + [rot(b, D)]


LINKS.append(
    Unit(
        "L21",
        "rocking-pallet-escapement",
        escapement,
        step,
        "twin",
        D,
        (
            Run("set", 0, TILT, 0.1, 1),
            Run("prime", 0, 5, 0.125, 2),
            Run("alternating", 0, 24, 1 / 96),
        ),
    )
)
