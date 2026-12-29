"""Single-post interstitial gears. Preserve the angular ratio even on offset ports."""

from dataclasses import dataclass
from math import cos, sin, acos, tan, atan2, pi, degrees
import numpy as np
from inventory import PITCH as P, S, g


@dataclass(frozen=True)
class Link:
    teeth: int
    near: tuple  # first mechanism's axle relative to this socket
    far: tuple

    @property
    def offset(self):
        return (np.array(self.near) + self.far) * 0.5

    @property
    def angle(self):
        x, y = np.array(self.far) - self.near
        return degrees(atan2(y, x))

    @property
    def gap(self):
        return float(np.linalg.norm(self.offset - self.near))

    def spin(self, drive):
        # All mating gears have even tooth counts. Equal slopes on both sides
        # cancel in the resulting follower angle, also at the fork.
        return (180 + (16 + self.teeth) * self.angle - 16 * drive) / self.teeth


D = 20.15 * S
A = D - P
LINKS = {
    "Relay": Link(16, (-P, 0), (P, 0)),
    "RA": Link(14, (D - 2 * P, 0), (P, 0)),
    "RB": Link(18, (16.2 * S - 2 * P, -12.82 * S + P), (P, 0)),
    "RC": Link(18, (16.2 * S - 2 * P, 12.82 * S - P), (P, 0)),
    "RD": Link(12, (23.1 * S - 2 * P, 0), (P, 0)),
    "RE": Link(14, (20.78 * S - 2 * P, 0), (P, 0)),
    "RF": Link(12, (D - 2 * P, 0), (P - A, 0)),
    "RG": Link(16, (A, -P), (0, P)),
}


def involute(angle):
    return tan(angle) - angle


def profile(n, d):
    # Same base pitch as the original 16-tooth gear. Adjust the tooth
    # thickness for the actual (not nominal) operating pressure angle.
    if n == 16 and abs(d - g.A * S) < 0.0001:
        return g.gear(16, 16, 18.0)
    m, r1, b1, a1, f1 = g.spec(16, 16, 18.0)
    r = m * n / 2
    rb = r * cos(g.PA)
    alpha = acos((rb + b1) / (d / S))
    target = (0.62 if n == 18 else 0.47) / S
    h = (
        pi / (2 * n)
        + involute(g.PA)
        + (0.165 * cos(g.PA) + (b1 + rb) * (involute(alpha) - involute(g.PA)) - target) / rb
    )
    tip = min(r + 1.11 * m, d / S - f1 - 0.48)
    foot = d / S - a1 - 0.48
    pts = []
    for i in range(n):
        for sign in (-1, 1):
            for x in ([foot] + list(np.linspace(rb, tip, 13)))[::-sign]:
                flank = h - involute(acos(min(1.0, rb / x))) + (0.005 if x == foot else 0.0)
                t = 2 * pi * i / n + sign * flank
                pts.append([x * cos(t), x * sin(t)])
    return np.array(pts)


def wheel(key):
    p = LINKS[key]
    upper = g.turn(profile(p.teeth, p.gap), p.spin(0))
    r = np.linalg.norm(upper, axis=1)
    if key == "RA":
        return slim(upper, r)
    if key == "Relay":
        return g.rotor(mode="relay", phase=p.spin(0))
    start = 2.58
    lo = min(3.4, 10.3 - (r.max() - start))
    outer = [(0, 2.81), (0.65, 2.81), (1.15, start), (lo, start)]
    for x in np.unique(np.round(r, 7)):
        outer.append((lo + x - start, upper * np.minimum(1, x / r)[:, None]))
    outer.append((12.0, upper))
    return g.solid(outer, g.bore(True))


# A narrow front post clears the 30-tooth 2:5 cog. The retaining
# shoulder is behind the front plates, not at the end of this post.
A_STEM = [
    (0, 1.46),
    (6.65, 1.46),
    (9.15, 3.71),
    (10.0, 3.71),
    (11.8, 2.19),
    (14.35, 2.19),
    (16.70, 4.26),
    (22.40, 4.26),
    (30.10, 11.55),
    (36.6, 11.55),
]


def slim(upper, r):
    start, begin = 2.80, 6.38
    outer = [(0, start / S), (begin / S, start / S)]
    for x in np.unique(np.round(r, 7)):
        outer.append(((begin - start) / S + x, upper * np.minimum(1, x / r)[:, None]))
    outer.append((12.0, upper))
    bore = [
        (0, 1.91),
        (6.37, 1.91),
        (8.97, 4.31),
        (10.26, 4.31),
        (12.02, 2.80),
        (14.07, 2.80),
        (16.46, 4.88),
        (12 * S, 4.88),
    ]
    return g.solid(outer, [(z / S, r / S) for z, r in bore])
