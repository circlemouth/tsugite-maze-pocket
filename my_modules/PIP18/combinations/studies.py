"""Intermeshing conjugate lobes and guided linkages."""

import numpy as np
import shapely as sh
from extras.solid import box, cut_bore, cyl, poly, top

from .parts import Run, Unit, at, polar, primary, rig, rot, turn


def lobe():
    # Epicycloid outside the pitch circle and conjugate hypocycloid
    # inside. These are chamber walls, not the timing teeth.
    curves = []
    for i in range(4):
        t = np.linspace(i * np.pi / 2, (i + 1) * np.pi / 2, 150, endpoint=False)
        s = 1 if i % 2 == 0 else -1
        curves.append((9 + s * 2.25) * np.exp(1j * t) - s * 2.25 * np.exp(1j * (1 + s * 4) * t))
    v = np.concatenate(curves)
    return sh.Polygon(np.column_stack((v.real, v.imag))).buffer(-0.245)


def blower(work):
    posts = [(0, 16.39), (18, -16.39)]
    frame = rig(work, 18, "forward", posts, arms=[[(0, 0), posts[0]], [(18, 0), posts[1]]])
    centers = sh.MultiPoint([(0, 0), (18, 0)])
    casing = centers.buffer(14.88, quad_segs=72) - centers.buffer(13.69, quad_segs=72)
    # Cut out two ports. Both wall segments are joined to the spine.
    casing -= sh.box(6.92, -18, 11.08, 18)
    walls = [poly(p, 3.06) for p in sh.get_parts(casing)]
    assert len(walls) == 2
    deck = turn(poly(lobe(), 3.40), -45)
    return [
        frame + walls[0] + walls[1],
        (deck + top(3.36, 4.18)) - cut_bore(),
        at((turn(deck, 90) + top(3.36, 4.18, 11.25)) - cut_bore(), 18),
    ]


def mirror(t, mode=0):
    return primary(t) + [rot(-t, 18)]


STUDIES = [Unit("L26", "timed-roots-lobes", blower, mirror, "forward", 18, output_phase=11.25)]


# The two end posts lie on perpendicular lines. A point at any
# non-central fraction of the bar describes part of an ellipse.
R = 10.85
HALF = R * 2**0.5


def trammel(work):
    from extras.solid import M, crank, link, pinhole

    posts = [(16.72, -4.69), (-4.69, 16.72), (14.68, 14.68)]
    base = rig(work, route="end", posts=posts)
    # Each inner guide grows from the empty quadrant. It bears on
    # the tall ends of the rod, leaving the diagonal link free below.
    face = box(10.96, -5.85, 19.83, -2.03, 11.66)
    face += box(19.77, -4.13, 21.69, 3.68, 11.68)
    face += M.batch_hull(
        [box(11.74, 12.63, 19.91, 14.48, 0.69), box(11.74, 2.03, 19.91, 14.48, 1.03, 11.18)]
    )
    face += box(12.37, 11.17, 17.45, 16.20, 11.6)
    base += face + face.mirror([1, -1, 0])
    hub = (cyl(4.59, 3.5) + top(3.46, 4.56) + crank(45, R)) - cut_bore()
    p = polar(R, 45)
    beam = link((HALF, 0), (0, HALF), 1.56, 3.0) + cyl(3.68, 3.0, 0, *p)
    beam -= at(pinhole(), *p)
    for q in ((HALF, 0), (0, HALF)):
        beam += cyl(1.57, 12.26, 0, *q)
    return [base, hub, beam]


def ellipse_arc(t, mode=0):
    from extras.law import spin

    p = polar(R, 45)
    return primary(t) + [spin(-t, p, polar(R, 45 + t) - p)]


STUDIES.append(
    Unit("L27", "elliptic-trammel", trammel, ellipse_arc, "end", runs=(Run("arc", -10, 10, 0.125),))
)


# Captive spiral with an integral travelling pointer. The groove is
# closed at both ends, so this unit has a finite input range.
PITCH = 4.16
FIRST = 6.49
ARC = 493.0
STROKE = PITCH * ARC / 360
SLIDE = 24.46


def counter(work):
    from extras.axial import dovetail
    from extras.solid import M

    track = sh.LineString(
        [polar(FIRST + PITCH * t / 360, -t) for t in np.linspace(-2, ARC + 2, 1190)]
    )
    disk = sh.Point(0, 0).buffer(14.84, quad_segs=58) - track.buffer(1.38, quad_segs=20)
    # The printed groove is open on the demonstration face. Follow
    # it from the back with a dogleg that clears the input gear.
    rotor = (poly(disk, 3.21) + cyl(3.94, 4.16) + top(4.10, 3.79)) - cut_bore()
    stem = f"""translate([{SLIDE},0,0]) rotate_extrude()
            polygon([[0,2.1],[1.50,2.1],[1.50,5.35],[2.46,6.40],[2.46,12.6],
                     [13.65,23.6],[0,23.6]]);"""
    frame = rig(work, route="end", extra=stem, arms=[[(0, 0), (SLIDE, 0)]])
    frame += dovetail(
        SLIDE - 1.69, SLIDE + 1.69, [(0, 2.55), (0.8, 2.55), (2.0, 1.57), (3.2, 1.57)]
    )
    guide = box(15.39, -4.38, 27.92, 4.38, 3.02)
    guide -= dovetail(
        SLIDE - 2.17 - STROKE, SLIDE + 2.17, [(-0.1, 3.02), (0.8, 3.02), (2.0, 2.04), (3.26, 2.04)]
    )
    x2 = 15.98
    guide += box(15.43, -1.18, 16.53, 1.18, 5.04)
    guide += cyl(0.91, 3.84, 0, FIRST)
    for x, r in [(FIRST, 0.91), (x2, 0.55)]:
        guide += M.batch_hull([cyl(r, 0.34, 3.60, x), cyl(r, 1.28, 8.60, (FIRST + x2) / 2)])
    return [frame, rotor, guide]


def readout(t, mode=0):
    return primary(t) + [(0.0, PITCH * t / 360, 0.0, 0.0)]


STUDIES.append(
    Unit(
        "L28", "spiral-turn-accumulator", counter, readout, "end", runs=(Run("wind", 0, ARC, 0.5),)
    )
)
