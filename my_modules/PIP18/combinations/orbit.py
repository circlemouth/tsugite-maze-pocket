"""Orthogonal slides, alternating feet and an envelope-guided rotor."""

import numpy as np
import shapely as sh
from extras.law import spin
from extras.solid import box, cyl, g, link, poly

from .parts import (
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
    turn,
)

XY = 1.88


def cross_slide(work):
    # The horizontal frame runs on two fixed posts. The crank's central
    # square can slide only vertically relative to that frame.
    posts = [(0, y) for y in (-15.75, 15.75)]
    h = 3.01
    saddle = box(-11.22, -12.77, 11.22, 12.77, h) - box(-8.92, -11.02, 8.92, 11.02, 3.5, -0.1)
    for x, y in posts:
        side = np.sign(y)
        saddle += link((0, 11.98 * side), (0, y), 4.65, h) - box(
            -8.92, -11.02, 8.92, 11.02, 3.5, -0.1
        )
        saddle += link((-XY, y), (XY, y), 4.34, h)
        saddle -= post_hole(x, y, XY + 0.04)
    shoe = box(-8.50, XY - 8.50, 8.50, XY + 8.50, h) - groove(0, XY, 4.60 + XY)
    return [rig(work, posts=posts), journal(XY, 90), saddle, shoe]


def cartesian(t, mode=0):
    x, y = polar(XY, 90 + t)
    return primary(t) + [shift(x=x), shift(x, y - XY)]


STEP = 1.68
FIXED = 14.00


def foot(work):
    posts = [(x, FIXED) for x in (0, 18)]
    body = rig(work, 18, "forward", posts, arms=[[(0, 0), (18, 0), *posts]])
    # Standard 16T upper teeth drive the two eccentrics in counter-rotation.
    # Each leg has a moving pivot and a SLOT over a fixed post. Both heels
    # move sideways together while the two toes rise and fall in opposition.
    leg = cyl(8.17, 3.02, n=136)
    leg += link((0, 0), (0, FIXED + STEP), 4.32, 3.02)
    leg += link((0, 16.22), (-0.53, 20.33), 1.84, 3.02)
    leg += link((-2.04, 20.35), (2.15, 20.35), 1.15, 3.02)
    leg -= groove(0, 0, 4.60 + STEP)
    leg -= post_hole(0, FIXED, STEP + 0.045, 90)
    leg = at(turn(leg, heading([-STEP, FIXED]) - 90), STEP)
    return [body, journal(STEP), at(journal(STEP, phase=11.25), 18), leg, at(leg, 18)]


def walk(t, mode=0):
    phases = primary(t) + [rot(-t, 18)]
    for x, a in ((0, t), (18, -t)):
        p = polar(STEP, a)
        angle = heading([0, FIXED] - p) - heading([-STEP, FIXED])
        phases.append(spin(angle, (x + STEP, 0), p - [STEP, 0]))
    return phases


E = 1.42
APEX = 11.52


def chamber(work):
    # Swept envelope of a rounded triangle with 3:1 nominal eccentric drive.
    # The casing limits rotation. Backlash means it cannot prescribe exact phase.
    disk = sh.Point(0, 0).buffer(8.48, quad_segs=48)
    for i in range(3):
        tip = sh.Point(*polar(APEX - 0.93, 120 * i)).buffer(0.93, quad_segs=20)
        disk = sh.union(disk, tip).convex_hull
    coords = np.array(disk.exterior.coords)
    positions = [sh.Polygon(g.turn(coords, a / 3) + polar(E, a)) for a in np.arange(0, 360, 0.5)]
    path = sh.union_all(positions).buffer(0.42, quad_segs=8).simplify(0.003)
    # Keep the two bearing posts outside the swept cavity.
    housing = poly(path.buffer(1.50).difference(path), 3.12)
    frame = rig(work, posts=[(0, -14.43), (0, 14.43)]) + housing
    rotor = poly(disk, 3.05) - groove(0, 0, 4.60 + E)
    rotor -= cyl(1.03, 3.36, -0.1, 8.99)
    return [frame, journal(E), at(rotor, E)]


def three(t, mode=0):
    return primary(t) + [spin(t / 3, (E, 0), polar(E, t) - [E, 0])]


ORBITS = [
    Unit("L09", "cartesian-orthogonal-slide", cross_slide, cartesian),
    Unit("L10", "alternating-slotted-legs", foot, walk, "forward", 18, output_phase=11.25),
    Unit("L11", "three-apex-chamber", chamber, three, runs=(Run(finish=1080),)),
]
