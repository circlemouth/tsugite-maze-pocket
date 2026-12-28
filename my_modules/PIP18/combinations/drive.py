"""Motion converters with a drive gear at the second port."""

from math import degrees, pi, radians, sin, tan

import numpy as np
import shapely as sh
from extras.law import spin
from extras.solid import box, cut_bore, cyl, g, link, poly, top

from .parts import (
    D,
    Run,
    Unit,
    at,
    gear,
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

THROW = 3.30


def rocker(work):
    # A trunnion carries the sliding block. Parallel guide rails swing
    # about the OUTPUT centre, so the working and return angles differ.
    h = 3.06
    # Long flats bear on the rails. Clip the four corners to keep
    # the fully extended slider within the storage sphere.
    corners = [
        (-9.50, -6.6),
        (-6.6, -9.50),
        (6.6, -9.50),
        (9.50, -6.6),
        (9.50, 6.6),
        (6.6, 9.50),
        (-6.6, 9.50),
        (-9.50, 6.6),
    ]
    shoe = at(poly(corners, h), THROW) - groove(THROW, 0, 4.60 + THROW)
    shaft = swivel(D, phase=11.25)
    for sign in [-1, 1]:
        shaft += link((-9.14, sign * 10.85), (14.35, sign * 10.85), 0.935, h)
    shaft += box(13.43, -10.91, 17.85, 10.91, h)
    shaft -= at(cut_bore(), D)
    for sign in [-1, 1]:
        shaft -= cyl(1.15, 3.35, -0.1, 15.63, sign * 6.28)
    return [rig(work, D, "forward"), journal(THROW), shaft, shoe]


def swing(t, mode=0):
    p = polar(THROW, t)
    a = heading([D - p[0], -p[1]])
    return primary(t) + [rot(a, D), spin(a, (THROW, 0), p - [THROW, 0])]


ECC = 1.90
PINION = 7.20


def rack_yoke(work):
    h = 3.05
    posts = [(2.8, y) for y in (-13.18, 13.18)]
    boxpath = link((-ECC, 0), (ECC, 0), 8.62, h)
    boxpath += box(5.5, -10.52, 11.22, 10.52, h)
    for x, y in posts:
        boxpath += link((x, 0), (x, y + np.sign(y) * ECC), 4.35, h)
        boxpath -= post_hole(x, y, ECC + 0.035, 90)
    boxpath -= groove(0, 0, 4.60 + ECC, ECC + 0.035)
    pitch = pi * PINION / 6
    centre = D - PINION
    for i in range(-3, 3):
        y = (i + 0.5) * pitch
        w = pitch / 4 - 0.165
        a, b = w - tan(g.PA), w + 1.63 * tan(g.PA)
        boxpath += poly(
            [
                (centre + 0.80, y - a),
                (centre + 0.80, y + a),
                (centre - 1.83, y + b),
                (centre - 1.83, y - b),
            ],
            h,
        )
    shaft = at(tooth_rotor(12, 12, d=14.60), D)
    return [rig(work, D, "forward", posts), journal(ECC), shaft, boxpath]


def reciprocate(t, mode=0):
    y = ECC * sin(radians(t))
    return primary(t) + [rot(-degrees(y / PINION), D), shift(y=y)]


DRIVES = [
    Unit("L01", "slotted-lever-quick-return", rocker, swing, "forward", D, output_phase=11.25),
    Unit("L02", "rack-and-yoke-reverser", rack_yoke, reciprocate, "forward", D),
]

# Trundle drive. One pitch of the negative envelope is copied at the
# exact driven pitch, so the two wheels run through three driver turns.
TRUNDLE = 8.06
STUD = 1.49


def pins(work):
    from extras.solid import M

    def path(a):
        point = polar(TRUNDLE, a) - [D, 0]
        return g.turn(point, 2 * a / 3)

    samples = np.linspace(-71, 71, 569)
    trace = np.asarray([path(a) for a in samples])
    # Each flank rides on a cylindrical post, never on another involute.
    rim = sh.Point(0, 0).buffer(D - TRUNDLE + 1.22, quad_segs=108)
    for j in range(12):
        channel = sh.LineString(g.turn(trace, 30 * j))
        rim = rim.difference(channel.buffer(STUD + 0.415, quad_segs=24))
    rim = rim.simplify(0.002, preserve_topology=True)
    assert isinstance(rim, sh.Polygon) and not rim.interiors
    wheel = poly(rim, 3.22) + cyl(5.94, 3.41) + top()
    for j in range(6):
        wheel -= at(cyl(1.61, 3.5, -0.1), *polar(7.68, 60 * j + 15))
    wheel = at(wheel - cut_bore(), D)
    basket = swivel()
    pin = cyl(STUD, 3.84, 0, TRUNDLE)
    pin += M.batch_hull([cyl(STUD, 0.32, 3.78, TRUNDLE), cyl(STUD, 0.46, 6.32, 5.72)])
    for j in range(8):
        basket += turn(pin, 45 * j)
    return [rig(work, D, "forward"), basket, wheel]


def pin_motion(t, mode=0):
    return primary(t) + [rot(-2 * t / 3, D)]


def spring(work):
    from extras.planar import sector

    # Two long coplanar leaves, and relief between the hard stops on
    # either side of each radial tongue. Only the unloaded ratio is used.
    rim = gear(26, 14) - cyl(10.22, 3.8, -0.1, n=192)
    hub = swivel(r=4.62)
    line = [polar(4.36 + 6.22 * u, 26 + 115 * u) for u in np.linspace(0, 1, 156)]
    leaf = poly(sh.LineString(line).buffer(0.51, quad_segs=12), 3.15)
    for phase in (0, 180):
        hub += turn(leaf, phase)
        hub += turn(poly(sector(-6.5, 6.5, 8.26, 4.16), 3.15), phase)
        for a in [-21.25, 11.5]:
            rim += turn(poly(sector(a, a + 9.75, 10.47, 6.62), 3.15), phase)
    return [rig(work, D, "forward"), hub + rim, at(tooth_rotor(14, 26, 180 / 14), D)]


def spring_motion(t, mode=0):
    return primary(t) + [rot(-t * 26 / 14, D)]


DRIVES.extend(
    [
        Unit("L03", "lantern-pin-and-scallop", pins, pin_motion, "forward", D, (Run(finish=1080),)),
        Unit(
            "L04",
            "two-leaf-torsion-gear",
            spring,
            spring_motion,
            "forward",
            D,
            (Run(finish=360 * 7, increment=1),),
        ),
    ]
)

# The selector carries a rotating idler on its own shouldered trunnion.
OFF = 3.40
MID = D / 2
PITCH = 11.96
Y = (PITCH**2 - MID**2) ** 0.5
ALPHA = heading([MID, Y])
GUIDE = 15.45


def selector(work):
    from extras.solid import M, radial

    posts = [(MID + s * 8, GUIDE) for s in (-1, 1)]
    frame = rig(
        work,
        D,
        "forward",
        extra="".join(f"spindle({x},{y},1);" for x, y in posts),
        arms=[[(0, 0), *posts, (D, 0)]],
    )
    ip = ALPHA + 180 + 180 / 10
    op = 180 - ALPHA + 180 / 14 - (ip + ALPHA) * 10 / 14
    inlet = tooth_rotor(14, 10, ALPHA, d=PITCH)
    outlet = at(tooth_rotor(14, 10, op, d=PITCH), D)
    # The shoulders are intentionally larger than the minor spindle.
    idle = gear(10, 14, ip, d=PITCH, height=3.0) - groove(0, 0, 2.28)
    stud = radial([(0, 2.28), (0.80, 2.28), (2.0, 1.26), (3.60, 1.26)])
    stud += cyl(1.26, 1.15, 3.55, end=2.34)
    stud += cyl(2.34, 2.04, 4.68)
    carriage = at(stud, MID, Y)
    for x, y in posts:
        collar = link((x, y - OFF), (x, y), 3.28, 3.04)
        collar -= radial_slot(x, y - OFF / 2)
        carriage += collar
    carriage += box(MID - 5.32, 13.04, MID + 5.32, 16.80, 3.04)
    # Each side of the bridge grows towards the other. The underside
    # clears all three rotating members even in the engaged position.
    carriage += box(MID - 2.25, 13.18, MID + 2.25, 16.60, 7.24)
    carriage += M.batch_hull([cyl(1.24, 0.29, 3.54, MID, Y), cyl(1.24, 0.68, 7.11, MID, Y + 3.43)])
    carriage += M.batch_hull([cyl(1.24, 0.26, 3.54, MID, 14.54), cyl(1.24, 0.68, 7.11, MID, 11.10)])
    return [frame, inlet, outlet, at(idle, MID, Y), carriage]


def radial_slot(x, y):
    from extras.solid import M

    def bar(r, h, z, end=None):
        return M.batch_hull(
            [cyl(r, h, z, x, y + sign * (OFF / 2 + 0.035), end) for sign in (-1, 1)]
        )

    return bar(2.06, 1, -0.2) + bar(2.06, 0.8, 0.8, 1.41) + bar(1.41, 1.8, 1.59)


def select(t, mode=0):
    y = OFF if mode == 2 else (t if mode == 1 else 0.0)
    a = t if mode != 1 else 0.0
    b = a if not mode else 0.0
    # Let both outside gears roll away from the withdrawing teeth.
    # Once their tips are clear, return both shafts to their starting angles.
    if mode == 1:
        a = (heading([MID, Y + y]) - ALPHA) * 24 / 14 * min(1, (OFF - y) / 0.57)
        b = -a
    return primary(a) + [
        rot(b, D),
        spin(-b * 14 / 10 if not mode else 0, (MID, Y), (0, y)),
        shift(y=y),
    ]


DRIVES.append(
    Unit(
        "L05",
        "pull-out-idler",
        selector,
        select,
        "forward",
        D,
        (Run("engaged", 0, 1800, 0.75), Run("withdraw-mm", 0, OFF, 0.025, 1), Run("free", mode=2)),
    )
)


# Unequal-link crank rocker. Unlike a parallelogram, the shorter arm
# can keep turning even when the output is already on the way back.
SHORT = 4.12
LONG = 9.03
BAR = np.hypot(D - SHORT, LONG)
REST = heading([D - SHORT, LONG])


def four_link(work):
    from extras.solid import crank, pinhole

    shaft = at((cyl(4.44, 3.44) + top(3.40, 4.4) + crank(90, LONG)) - cut_bore(), D)
    rod = cyl(10.37, 3.0, 0, SHORT, 0) + link((SHORT, 0), (D, LONG), 1.55, 3.0)
    rod += cyl(3.65, 3.0, 0, D, LONG)
    rod -= groove(SHORT, 0, 4.60 + SHORT)
    rod -= at(pinhole(), D, LONG)
    return [rig(work, D, "forward"), journal(SHORT), shaft, rod]


def wiper(t, mode=0):
    p = polar(SHORT, t)
    b = np.array([D, 0.0]) - p
    dist = np.hypot(*b)
    x = (BAR**2 - LONG**2 + dist**2) / (2 * dist)
    y = (BAR**2 - x * x) ** 0.5
    delta = (b * x + np.array([-b[1], b[0]]) * y) / dist
    arm = heading(delta - b) - 90
    return primary(t) + [rot(arm, D), spin(heading(delta) - REST, (SHORT, 0), p - [SHORT, 0])]


DRIVES.append(Unit("L18", "unequal-crank-rocker", four_link, wiper, "forward", D))
