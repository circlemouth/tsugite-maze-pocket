"""Read two independent inputs or exchange a short angular stroke for a pinch."""

from math import hypot

from extras.law import spin
from extras.solid import box, cyl, link, poly

from .parts import (
    D,
    Run,
    Unit,
    at,
    groove,
    heading,
    journal,
    polar,
    post_hole,
    primary,
    rig,
    rot,
    shift,
    swivel,
    tooth_rotor,
    turn,
)

OFFSET = 1.70


def beam(work):
    p = OFFSET
    spindle = journal(p, 90)
    bar = link((0, p), (D, p), 2.73, 3.06)
    bar += cyl(8.22, 3.06, 0, 0, p)
    bar += link((D - 2 * p, p), (D + 2 * p, p), 8.22, 3.06)
    bar -= groove(0, p, 4.60 + p)
    bar -= groove(D, p, 4.60 + p, 2 * p + 0.04)
    return [rig(work, D, "twin"), spindle, at(spindle, D), bar]


def compare(a, b):
    # Coupler angle is the angle between the eccentric centres. The slot
    # takes up the change in their distance for *any* pair of input phases.
    p, q = polar(OFFSET, 90 + a), polar(OFFSET, 90 + b) + [D, 0]
    length = hypot(*(q - p))
    assert D - 2 * OFFSET - 1e-7 <= length <= D + 2 * OFFSET + 1e-7
    return primary(a) + [rot(b, D), spin(heading(q - p), (0, OFFSET), p - [0, OFFSET])]


def phases(t, mode=0):
    return compare(t, [t, -t, t + 180, 0][mode])


LATCH = 2.65


def gate(work):
    # Each independent rotor has a notch in its rim. The shoulder
    # underneath the upper gear is left intact around the spindle.
    h = 3.08
    posts = [(x, 14.96) for x in (0, D)]
    # Keep the standard bore right through the lower hub.
    rotor = swivel(r=4.43) + (cyl(7.37, 3.17) - cyl(3.7, 3.33, -0.1))
    rotor -= box(-2.44, 4.68, 2.44, 8.12, 3.42, -0.08)
    bar = link((0, 13.54), (D, 13.54), 1.69, h)
    for x, y in posts:
        bar += link((x, y), (x, y + LATCH), 4.38, h)
        bar += box(x - 1.83, 7.92, x + 1.83, y, h)
        bar -= post_hole(x, y + LATCH / 2, LATCH / 2 + 0.03, 90)
    return [rig(work, D, "twin", posts, arms=[[(0, 0), (D, 0), *posts]]), rotor, at(rotor, D), bar]


def both(t, mode=0):
    left, right, slide = [(t, 90, 0), (0, t, 0), (0, 0, t)][mode]
    return primary(left) + [rot(right, D), shift(y=-slide)]


def pincers(work):
    jaw = link((0.91, 7.24), (3.43, 16.62), 1.52, 3.22)
    jaw += poly([(2.37, 16.94), (4.87, 14.32), (4.98, 18.48), (2.83, 18.48)], 3.22)
    jaw += link((1.32, -7.67), (4.36, -15.25), 1.07, 3.22)
    jaw = at(jaw, -1.075)
    gear = tooth_rotor(16, 16, d=18)
    return [
        rig(work, 18, "forward"),
        gear + jaw,
        at(turn(gear, 11.25) + jaw.mirror([1, 0, 0]), 18),
    ]


def grip(t, mode=0):
    return primary(t) + [rot(-t, 18)]


LOGIC = [
    Unit(
        "L06",
        "two-crank-phase-beam",
        beam,
        phases,
        "twin",
        D,
        tuple(Run(label, mode=j) for j, label in enumerate(("same", "opposed", "offset", "one"))),
    ),
    Unit(
        "L07",
        "two-key-bolt",
        gate,
        both,
        "twin",
        D,
        (Run("left"), Run("right", mode=1), Run("push-mm", 0, LATCH, 0.025, 2)),
    ),
    Unit(
        "L08",
        "synchronous-pincers",
        pincers,
        grip,
        "forward",
        18,
        (Run("jaw", -15.25, 15.25, 0.125),),
        11.25,
    ),
]
