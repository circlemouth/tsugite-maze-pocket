"""Collision tests on exported shells. Millimetres, independent of the display."""

from functools import lru_cache
from itertools import combinations
from pathlib import Path
import numpy as np
import fcl
from arrangements import train, fixture, unique_holes
from combinations.trains import DEMOS
from inventory import ALL, read, S, lookup, bed_orientation
from common import read_mesh
from extras.law import flex, DOG_ANGLE
from extras.motion_check import body, clash, window, flexure


@lru_cache(maxsize=24)
def get(folder, k):
    return bed_orientation(k, read_mesh(Path(folder) / "STL" / (k + ".stl")))


def split(vf):
    v, f = vf
    a = v[f]
    t = np.roll(a, -1, axis=1)
    b = np.where((a[:, :, 2:3] < t[:, :, 2:3]), a, t)
    c = np.where((a[:, :, 2:3] < t[:, :, 2:3]), t, a)
    return np.stack((b, c), axis=2), a[:, :, 2].min(1), a[:, :, 2].max(1)


@lru_cache(None)
def pawl():
    return flexure([split(vf) for vf in read("K05")])


def bend(key, states, field):
    if key == "K05":
        h = pawl()(states[1][0])
        field = (0, flex, h + 0.002 if h else 0.0)
    return field


def posed(folder, rows):
    for p, states, field in rows:
        field = bend(p.code, states, field)
        for j, ((v, f), (r, d)) in enumerate(
            zip(get(folder, p.code), p.motions(states), strict=True)
        ):
            if field and field[0] == j:
                _, fn, value = field
                v = S * fn(v / S, value)
            yield p, j, v @ r.T + d, f


class Bench:
    """Per-shell exact triangle tests at each commanded pose."""

    def __init__(self, folder, rows):
        self.folder = folder
        self.placed = [p for p, _, _ in rows]
        unique_holes(self.placed)
        self.objects = {}
        self.was = {}
        self.rest = {}
        self.transforms = {}
        self.bounds = {}
        for i, (p, q, _) in enumerate(rows):
            shapes = get(folder, p.code)
            assert len(shapes) == len(q), (p.code, len(shapes), len(q))
            for j, part in enumerate(shapes):
                self.objects[i, j] = body(part)
                self.rest[i, j] = part
                v = part[0]
                self.bounds[i, j] = (v.min(axis=0), v.max(axis=0))
        self.pairs = list(combinations(self.objects.keys(), 2))
        self.first = True

    def set(self, rows):
        for i, (p, q, extra) in enumerate(rows):
            assert p == self.placed[i]
            field = bend(p.code, q, extra)
            if field:
                j, fn, value = field
                tag = np.array(value).tobytes()
                if self.was.get((i, j)) != tag:
                    self.was[i, j] = tag
                    v, f = self.rest[i, j]
                    warped = S * fn(v / S, value)
                    self.objects[i, j] = body((warped, f))
                    self.bounds[i, j] = (warped.min(0), warped.max(0))
                    self.transforms.pop((i, j), None)
            for j, (r, d) in enumerate(p.motions(q)):
                if j == 0 and (i, j) in self.transforms:
                    continue
                self.objects[i, j].setTransform(fcl.Transform(r, d))
                self.transforms[i, j] = (r, d)

    def collisions(self, rows):
        self.set(rows)
        out = []
        for a, b in self.pairs:
            i, j = a
            k, other = b
            if j == other == 0 and not self.first and (a not in self.was and b not in self.was):
                continue
            # K07's two dogs deliberately meet at the pickup angle.
            if (
                i == k
                and self.placed[i].code == "K07"
                and j == 1
                and other == 2
                and abs(rows[i][1][1][0]) >= DOG_ANGLE
            ):
                continue
            if clash(self.objects[a], self.objects[b]):
                out.append((i, self.placed[i].code, j, k, self.placed[k].code, other))
        self.first = False
        return out


def trials(key, include_input=False):
    from board_examples import starter

    example = starter if include_input else fixture
    if key in DEMOS:
        yield DEMOS[key][1].grid(), lambda t: train(key, t)
    elif key in lookup:
        for r in lookup[key].runs:
            yield r.grid(), lambda t, mode=r.mode: example(key, t, mode)
    else:
        lo, hi, step = window(key) if key.startswith("K") else (0, 360, 0.5)
        yield np.linspace(lo, hi, round((hi - lo) / step) + 1), lambda t: example(key, t)


def sample(k, folder, limit=0):
    fault = {}
    count = 0
    for idx, (grid, fn) in enumerate(trials(k)):
        if limit:
            grid = np.linspace(grid[0], grid[-1], min(limit, len(grid)))
        b = Bench(folder, fn(grid[0]))
        for t in grid:
            for p in b.collisions(fn(t)):
                fault.setdefault(p, (idx, float(t)))
            count += 1
    return count, fault


if __name__ == "__main__":
    import sys
    import time

    root = Path(sys.argv[1])
    for k in sys.argv[3:] or [*ALL, *DEMOS]:
        start = time.time()
        count, bad = sample(k, root, int(sys.argv[2]))
        print(k, count, round(time.time() - start, 2), len(bad), bad, flush=True)
