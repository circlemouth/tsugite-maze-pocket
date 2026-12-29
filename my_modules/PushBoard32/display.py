"""Optional parking layout with each registered mechanism exactly once.

Reserve an empty column for each vertical strap. Put on all straps before
the mechanisms and remove the mechanisms before taking the panels apart.
"""

from collections import Counter
from itertools import combinations
import numpy as np
from dock import SEAT
from arrangements import Place, unique_holes
from inventory import ALL
from verify_motion import get

ROWS = [
    "Start Relay Straight Left Right Split Pulse Orbit",
    "Half Double TwoFifths FiveHalves Ratio17 Ratio30 TwinPulse K01",
    "Geneva K02 K03 K04 K05 K06 K07 K10",
    "K08 K09 E08 H01 I03 L01 L03 L14",
    "L04 L05 L06 L16 L10 L07 L17 L22",
    "L18 L19 L30 L28 L21 L15 L27 L29",
    "L02 L08 L09 L11 L12 L13 L20 L23",
    "L25 Rock F06 G06 L24 Slide L26",
]
PARK = [
    Place(code, 1 + 3 * i, y)
    for row, y in zip(ROWS, [1, 3, 5, 7, 9, 11, 14, 17], strict=True)
    for i, code in enumerate(row.split())
]


def joins():
    for x in [5, 11, 17]:
        for y in [2, 6, 12, 18]:
            yield (x, y), (x + 1, y)
    for y in [4, 9, 14]:
        for x in [0, 6, 12, 18]:
            yield (x, y), (x, y + 1)


def strap_clearance(folder, places, seams):
    """A straight stroke into each occupied hole must clear all straps.

    Only fixed shells extend to the rear of the machine at the initial pose.
    Triangle projection also covers the overhangs of the wide fork.
    """
    from release import crossing, faces
    from combinations.spatial import zmat

    barriers = []
    for a, b in seams:
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1
        v, f = get(folder, "Join")[0]
        mid = (np.asarray(a) + np.asarray(b)) * 16.0
        v = v @ zmat(90 if a[0] == b[0] else 0).T + np.r_[mid, SEAT - 4.2]
        barriers.append((v.min(0), v.max(0), faces([(v, f)])[1]))
    for p in places:
        shells = get(folder, p.code)
        assert all(v[:, 2].max() < SEAT - 4.2 for v, f in shells[1:])
        v, f = shells[0]
        v = v @ zmat(p.heading).T + [32 * p.x, 32 * p.y, 0.0]
        lo, hi = v.min(0), v.max(0)
        for low, high, back in barriers:
            if not np.any(hi <= low) and not np.any(lo >= high):
                assert crossing(faces([(v, f)])[0], back) < 1e-4, (p, low)


def check(folder):
    assert Counter(p.code for p in PARK) == Counter(ALL)
    used = set(unique_holes(PARK))
    for a, b in joins():
        assert a not in used and b not in used, (a, b)
        used.update([a, b])
    strap_clearance(folder, PARK, joins())
    bounds = {}
    for p in PARK:
        v = np.concatenate([v for v, f in get(folder, p.code)]) + [32 * p.x, 32 * p.y, 0.0]
        bounds[p.code] = (v.min(0)[:2], v.max(0)[:2])
        if (v.min(0)[:2] < -16).any() or (v.max(0)[:2] > [752, 624]).any():
            print("edge", p, v.min(0), v.max(0))
    gaps = []
    for a, b in combinations(bounds, 2):
        x, y = bounds[a]
        u, v = bounds[b]
        gaps.append((max((u - y).max(), (x - v).max()), a, b))
    return sorted(gaps)


if __name__ == "__main__":
    import sys

    print(check(sys.argv[1])[:12])
