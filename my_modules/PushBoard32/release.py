"""Check straight withdrawal with initial gear phases held fixed.

The bed plane is the front of the toy. Scan rear-facing triangles of A
against front-facing triangles of B. Plane height differences are affine on
each convex intersection, so extrema occur at the intersection vertices.
Board flexures are intentionally handled separately from rigid neighbours.
"""

from itertools import combinations
import numpy as np
import shapely as sh
from verify_motion import posed
from board_examples import case, starter, placements, center
from inventory import ALL
from couplers import LINKS


def faces(parts):
    t = np.concatenate([v[f] for v, f in parts])
    norm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    return (t[norm[:, 2] > 1.0e-10], t[norm[:, 2] < -1.0e-10])


def plane(t, xy):
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    return t[:, 0, 2] - np.einsum("ij,ij->i", xy - t[:, 0, :2], n[:, :2]) / n[:, 2]


def crossing(a, b):
    # Clip broadly before building the 2-D index.
    lo = np.maximum(a[:, :, :2].min((0, 1)), b[:, :, :2].min((0, 1)))
    hi = np.minimum(a[:, :, :2].max((0, 1)), b[:, :, :2].max((0, 1)))
    if np.any(lo >= hi):
        return 0.0

    def subset(t):
        xy = t[:, :, :2]
        return t[np.all((xy.max(1) > lo) & (xy.min(1) < hi), axis=1)]

    a, b = subset(a), subset(b)
    if not len(a) or not len(b):
        return 0.0
    u, v = sh.polygons(a[:, :, :2]), sh.polygons(b[:, :, :2])
    i, j = sh.STRtree(v).query(u)
    if not len(i):
        return 0.0
    keep = a[:, :, 2].max(1)[i] > b[:, :, 2].min(1)[j]
    i, j = i[keep], j[keep]
    results = sh.intersection(u[i], v[j])
    mask = sh.area(results) > 1.0e-10
    if not mask.any():
        return 0.0
    xy, ids = sh.get_coordinates(results[mask], return_index=True)
    return max(0.0, float(np.max(plane(a[i[mask][ids]], xy) - plane(b[j[mask][ids]], xy))))


def dependencies(root, rows):
    units = {p: [] for p, _, _ in rows}
    for p, _, v, f in posed(root, rows):
        units[p].append((v, f))
    groups = [faces(o) for o in units.values()]
    near = {}
    for i, j in combinations(range(len(groups)), 2):
        for a, b in [(i, j), (j, i)]:
            dist = crossing(groups[a][0], groups[b][1])
            if dist > 0.0001:
                near[a, b] = dist
    return near


def order(rows, deps):
    # Each arrow a->b requires a installed before b, b removed before a.
    waiting = set(range(len(rows)))
    out = []
    while waiting:
        free = [i for i in waiting if not any(a in waiting and b == i for a, b in deps)]
        if not free:
            break
        i = min(free, key=lambda i: (rows[i][0].code in LINKS, i))
        waiting.remove(i)
        out.append(i)
    return out, sorted(waiting)


def describe(k, rows, root):
    rows, _ = center(rows)
    blocked = dependencies(root, rows)
    sequence, cycle = order(rows, blocked)
    return dict(
        key=k,
        order=sequence,
        cycle=cycle,
        labels=[p.code for p, _, _ in rows],
        edges=[[i, j, round(d, 4)] for (i, j), d in blocked.items()],
    )


if __name__ == "__main__":
    import sys
    import json
    from pathlib import Path

    root = Path(sys.argv[1])
    for k in sys.argv[2:] or [k for k, _ in placements()] + list(ALL):
        rows = starter(k) if k in ALL else case(k)
        print(json.dumps(describe(k, rows, root), separators=(",", ":")), flush=True)
