"""Reject disconnected or mistimed trains even if the meshes never collide."""

from itertools import combinations
from math import degrees, atan2, remainder
import numpy as np
from inventory import CATALOG, PITCH, S, g
from couplers import LINKS
from arrangements import phase


def ports(rows):
    for i, (p, q, _) in enumerate(rows):
        xy = np.array([p.x, p.y]) * PITCH
        k = p.code
        if k in LINKS:
            link = LINKS[k]
            center = xy + g.turn(link.offset, p.heading)
            yield (i, 1, k), center, link.teeth, link.spin(0.0) + q[1][0] + p.heading
        else:
            u = CATALOG[k]
            seen = set()
            for _, j, x, y, _ in u.ports:
                if j in seen:
                    continue
                seen.add(j)
                center = xy + g.turn(np.array([x, y]) * S + u.offset, p.heading)
                yield (i, j, k), center, 16, phase(k, j) + q[j][0] + p.heading


def graph(rows):
    result = {}
    for (a, x, n, p), (b, y, m, q) in combinations(ports(rows), 2):
        if a[0] == b[0]:
            continue
        d = y - x
        radius = float(np.linalg.norm(d))
        k, h = a[2], b[2]
        if {k, h} == {"RB", "RA"}:
            target = float(
                np.linalg.norm(np.array([32.0, 0.0]) - LINKS["RB"].offset - LINKS["RA"].offset)
            )
        elif k in LINKS and k != "Relay":
            target = LINKS[k].gap
        elif h in LINKS and h != "Relay":
            target = LINKS[h].gap
        else:
            target = PITCH
        if abs(radius - target) > 1e-5:
            continue
        ang = degrees(atan2(d[1], d[0]))
        error = abs(remainder(n * p + m * q - (n + m) * ang - 180, 360))
        assert error < 2.0, (a, b, error)
        result[a, b] = error
    visited = {0}
    for _ in range(len(rows)):
        for a, b in result:
            if a[0] in visited or b[0] in visited:
                visited.update([a[0], b[0]])
    assert len(visited) == len(rows) and len(result) == len(rows) - 1, (visited, rows, result)
    return result
