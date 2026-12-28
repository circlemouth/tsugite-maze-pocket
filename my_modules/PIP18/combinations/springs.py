"""A ratchet BETWEEN shafts, not between shaft and frame."""

import numpy as np
from extras.planar import sector
from extras.solid import cut_bore, cyl, g, poly, radial, solid, top

from .parts import D, Run, Unit, at, gear, polar, primary, rig, rot, tooth_rotor, turn

PITCH = 22.5
PICKUP = 4.0


def saw(z):
    # V profile on the tooth ends also captures the concentric ring.
    points = []
    rise = np.interp(z, [0, 0.50, 1.68, 2.86, 3.36], [0, 0, 0.98, 0, 0])
    for j in range(16):
        for a in np.linspace(0, PITCH - 0.085, 31):
            r = 6.28 + 1.42 * np.clip((a - 8.75) / 12.40, 0, 1)
            points.append(polar(r + rise, j * PITCH + a))
    return np.array(points)


def freewheel(work):
    z = [0, 0.5, 1.68, 2.86, 3.36]
    star = solid(g.solid([(h, saw(h)) for h in z], [(0, 2), (3.36, 2)], False))
    hub = (star + top(3.32, 5.7)) - cut_bore()
    band = gear(26, 14) - cyl(11.23, 3.64, -0.1, n=204)
    lip = radial([(-0.1, 8.15), (0.50, 8.15), (1.68, 9.13), (2.86, 8.15), (3.52, 8.15)], 224)
    for angle in (0, 180):
        guide = poly(sector(106, 166, 11.35), 3.34) - lip
        spring = poly(sector(5.7, 85, 9.99, 9.08), 3.24)
        spring += poly(sector(76, 85, 11.43, 9.16), 3.24)
        spring += poly(sector(PICKUP, 9.48, 9.73, 8.00), 3.24)
        band += turn(guide + spring, angle)
    return [rig(work, D, "forward"), hub, at(tooth_rotor(14, 26, 180 / 14), D), band]


def overrun(t, mode=0):
    ring = 0 if mode else max(0, t - PICKUP)
    return primary(t) + [rot(-ring * 26 / 14, D), rot(ring)]


def spread(v, delta):
    # Radial cantilever approximation. The root, guard sectors and gear
    # teeth remain rigid. Vertices on each tip have equal radial lift.
    r = np.linalg.norm(v[:, :2], axis=1)
    angle = np.degrees(np.arctan2(v[:, 1], v[:, 0])) % 180
    q = np.clip((76 - angle) / 66, 0, 1)
    weight = (r < 10.12) & (angle < 76) & (angle > 3.9)
    xyz = v.copy()
    xyz[:, :2] *= (1 + weight * delta * 0.5 * q * q * (3 - q) / np.maximum(0.01, r))[:, None]
    return xyz


SPRINGS = [
    Unit(
        "L17",
        "overrunning-clutch",
        freewheel,
        overrun,
        "forward",
        D,
        (Run("drive"), Run("coast", -360, 0, 0.25, 1)),
    )
]


def lift(t, mode=0):
    # Envelope sampled by the 5.48° wide pawl. Drop immediately after
    # the shoulder. 0.045 mm additional lift clears chordal error.
    a = (-t) % PITCH
    if not mode or a > PITCH - PICKUP:
        return 0.0
    return float(
        max(0.0, 6.28 + 0.98 + 1.42 * np.clip((a + 9.48 - 8.75) / 12.40, 0, 1) - 8 + 0.045)
    )
