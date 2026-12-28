"""Roller chain with alternating captive inner and outer links. No loose axles."""

import math as m
from extras.solid import np, g, M, radial, cyl, link, frame, top, cut_bore

STEP = 7.70
SPAN = 3 * STEP
TOTAL = 12
PIN = 1.54
NECK = 0.94
SHOULDER = 2.61
SLEEVE = 3.30
ROOT = STEP - SLEEVE - 0.44


def pins(t):
    """One pitch in 60 degrees. Tangent chord switches exactly at +/-30."""
    k = m.floor((t + 30) / 60)
    a = t - 60 * k
    e = np.array([STEP, 0])
    left = [g.turn(e, ang + a) for ang in (90, 150, 210, 270)]
    right = [g.turn(e, ang + a) + 3 * e for ang in (-90, -30, 30, 90)]
    loop = left + [left[-1] + e, left[-1] + 2 * e] + right + [right[-1] - e, right[-1] - 2 * e]
    return np.roll(np.asarray(loop), -k, axis=0)


def heading(v):
    return m.degrees(m.atan2(v[1], v[0]))


def sprocket(phase):
    # The lower lip catches the expanded bushing above it.
    gear = cyl(5.41, 2.24, n=156)
    # Every other gap has a bridge at the top. A long tooth fits under
    # that bridge and provides extra lateral drive and axial retention.
    toe = link((4.65, 0), (6.95, 0), 0.68, 0.80)
    for a in (0, 120, 240):
        gear += toe.rotate([0, 0, phase + a])
    profile = [
        (-0.1, SHOULDER + 0.44),
        (0.44, SHOULDER + 0.44),
        (1.42, SLEEVE + 0.44),
        (2.38, SLEEVE + 0.44),
    ]
    groove = radial(profile, 84).translate([STEP, 0, 0])
    for i in range(6):
        gear -= groove.rotate([0, 0, 30 + 60 * i])
    hub = radial([(2.22, ROOT - 0.03), (2.54, ROOT - 0.03), (3.98, 5.11), (6.95, 5.11)])
    return (gear + hub + top(6.94, 5.11)) - cut_bore()


def inner():
    outside = radial([(0, SHOULDER), (0.44, SHOULDER), (1.42, SLEEVE), (2.16, SLEEVE)], 84)
    hole = radial(
        [(-0.15, PIN + 0.44), (0.55, PIN + 0.44), (1.35, NECK + 0.44), (2.36, NECK + 0.44)], 72
    )
    return (
        link((0, 0), (STEP, 0), 0.79, 2.16)
        + outside
        + outside.translate([STEP, 0, 0])
        - hole
        - hole.translate([STEP, 0, 0])
    )


def outer():
    # Two pins grow from the plate and meet above the neighboring rings.
    post = radial([(0, PIN), (0.55, PIN), (1.35, NECK), (6.86, NECK)], 72)
    roof = M.batch_hull(
        [cyl(NECK, 4.29, 2.57, n=72), cyl(NECK, 1.15, 5.71, STEP / 2 - 0.77, 0, n=72)]
    )
    half = post + roof
    return half + half.mirror([1, 0, 0]).translate([STEP, 0, 0])


def chain(work):
    parts = [frame(work, SPAN), sprocket(60), sprocket(0).translate([SPAN, 0, 0])]
    rings = (inner(), outer())
    for i, (a, b) in enumerate(zip(pins(0), np.roll(pins(0), -1, axis=0))):
        parts.append(rings[i % 2].rotate([0, 0, heading(b - a)]).translate([*a, 0]))
    return parts
