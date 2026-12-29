"""Grid placements with an explicit anchor, printed orientation and shell motion."""

from dataclasses import dataclass
from functools import lru_cache
import numpy as np

from inventory import CATALOG, PITCH, S, g, lookup
from couplers import LINKS
from combinations.trains import arrange, mesh_pairs
from combinations.spatial import zmat, matrix
from combinations.motion import warp
from extras.law import spin, poses as kposes, IDLE
from variants import VARIANTS, poses as vposes
import layout


@dataclass(frozen=True)
class Place:
    code: str
    x: int
    y: int
    heading: int = 0

    def holes(self):
        yield self.x, self.y
        if self.code not in LINKS:
            for pt in CATALOG[self.code].stud():
                yield tuple(
                    (
                        np.rint(g.turn(np.array(pt), self.heading) / PITCH).astype(int)
                        + [self.x, self.y]
                    ).tolist()
                )

    def motions(self, states):
        # Mesh coordinates already include the anchor change and the nutating
        # plate can tilt in all three dimensions. Conjugate the entire pose.
        h = zmat(self.heading)
        c = np.array([self.x * PITCH, self.y * PITCH, 0.0])
        if self.code in LINKS:
            anchor = np.r_[LINKS[self.code].offset, 0.0]
        else:
            u = CATALOG[self.code]
            anchor = np.r_[u.offset, 0.0] - [S * u.origin, 0.0, 0.0]
        for pose in states:
            r = matrix(pose)
            yield h @ r, c + h @ (S * np.array(pose[1:4]) + anchor - r @ anchor)


def unique_holes(places):
    holes = {}
    for p in places:
        for pt in p.holes():
            if pt in holes:
                raise ValueError((pt, holes[pt], p))
            holes[pt] = p
    return holes


def span_bounds(places):
    xy = np.array(list(unique_holes(places)))
    return xy.min(axis=0), xy.max(axis=0)


def relays(key, a, x, y, h=0, direction=None):
    link = LINKS[key]
    theta = -16 * a / link.teeth
    if direction is not None:
        theta += (16 + link.teeth) * (direction - link.angle) / link.teeth
    return Place(key, int(x), int(y), h), [IDLE, spin(theta)], None


def driven(key, t, mode=0):
    if key in lookup:
        return lookup[key].drive(t, mode), warp(key, t, mode)
    if key.startswith("K"):
        return kposes(key, t), None
    if key in VARIANTS:
        return vposes(VARIANTS[key], t), None
    if key == "Relay":
        return [IDLE, spin(t - 11.25)], None
    return stock(key, t), None


def stock(k, t):
    u = CATALOG[k]
    q = [IDLE, spin(t, (u.origin, 0))]
    if k in ["Relay", "Start"]:
        return q
    phase = layout.phase(k, t)
    if k == "Orbit":
        for j in range(3):
            p = g.turn(np.array([8.925, 0]), 120 * j)
            q.append(spin(phase[j + 1], p, g.turn(p, t * 12 / 42) - p))
    elif k == "Slide":
        q.append((0.0, 0.0, phase[1], 0.0))
    elif k == "Rock":
        q.append(spin(phase[1], (0, -14)))
    else:
        q.append(spin(phase[1], (-u.origin, 0)))
    return q


def phase(k, i):
    if k in lookup:
        return lookup[k].port_phase(i)
    if i == 2 and CATALOG[k].span == 18 and k != "Geneva":
        return 11.25
    return 0.0


def neighbor(k, p, t):
    inlet, i, x, y, h = p
    if k == "L25" and i > 1:
        return relays("RC" if y > 0 else "RB", t, 2, 1 if y > 0 else -1)
    if k == "L01" and inlet:
        return relays("RA", t, -1, 0, 180)
    if k == "L01" and not inlet:
        return relays("Relay", t, 2, 0)
    if x > 18 and h == 0:
        code = {"K09": "RD", "L16": "RE"}.get(k, "RA")
        return relays(code, t, 2, 0)
    if x > 18 and abs(h) == 90:
        return relays(
            "RG", t, 1, 1 if h > 0 else -1, direction=LINKS["RG"].angle * (1 if h > 0 else -1)
        )
    j = int(x > 0)
    dx, dy = np.rint(g.turn(np.array([1, 0]), h)).astype(int)
    return relays("Relay", t, j + dx, dy, h % 360)


def fixture(k, t=0.0, mode=0):
    states, field = driven(k, t, mode)
    items = [(Place(k, 0, 0), states, field)]
    for port in CATALOG[k].ports:
        i = port[1]
        items.append(neighbor(k, port, t if k == "Relay" else phase(k, i) + states[i][0]))
    return items


@lru_cache(None)
def plan(name):
    nodes = arrange(name, 0)
    previous = {}
    for a, b in mesh_pairs(nodes):
        (i, s, _), (j, _, _) = sorted([a, b], key=lambda v: nodes[v[0]].x)
        previous[j] = (i, s)
    out = [Place(nodes[0].code, 0, 0)]
    for j, n in enumerate(nodes[1:], 1):
        i, s = previous[j]
        prior = nodes[i].code
        x, y = out[i].x, out[i].y
        if prior == "L25":
            down = s == 2
            p = Place("RC" if down else "RB", x + 2, y + (1 if down else -1))
        else:
            extent = CATALOG[prior].span if s == 2 else 0.0
            x += 1 + int(bool(extent))
            if n.code != "Relay":
                p = Place(n.code, x, y, n.heading)
            elif extent > 18 and prior != "L01":
                key = (
                    "RE"
                    if prior == "L16"
                    else "RF"
                    if j + 1 < len(nodes) and nodes[j + 1].code == "L01"
                    else "RA"
                )
                p = Place(key, x, y)
            elif j + 1 < len(nodes) and nodes[j + 1].code == "L01":
                p = Place("RA", x, y, 180)
            else:
                p = Place("Relay", x, y)
        out.append(p)
    unique_holes(out)
    return tuple(out)


def train(name, t=0.0):
    placed = []
    for p, n in zip(plan(name), arrange(name, t), strict=True):
        if n.code == "Relay":
            placed.append(relays(p.code, 11.25 - n.states[1][0], p.x, p.y, p.heading))
        else:
            placed.append((p, n.states, n.field))
    return placed
