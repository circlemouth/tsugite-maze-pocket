"""Estimate internal clearance between poses by refining low-clearance intervals.

Use the same exported triangles as the discrete tests. The rates are design
allowances for the prescribed paths, not measured speeds. They do not describe
free motion due to play, friction, or deflection outside the given fields.
"""

import json
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from math import radians
from pathlib import Path

import fcl
import numpy as np
from common import read_mesh
from screen import table

from .generate import IDS, inventory, lookup, path
from .motion import Scene, parameter, warp
from .springs import PICKUP, PITCH

# In STL order after the frame. Conservative mm per radian of control.
# The port tip radius is under 10. Moving-axis bodies include translation:
# L01: |theta'| <= 3.30/16.85. L06: <=3.4/16.75. L10: <=1.68/12.32.
# L14: 9.4 + 2*5.7. L16: 2*ORBIT/3 plus twice the pinion tip radius.
# L18: the rod angle is the argument of the vector between crank pin and
# output centre plus a law-of-cosines angle. Over lengths 16.03..24.27
# its absolute derivative is below 0.6. L19: the minimum altitude of
# the link triangle exceeds 5 mm. L24: the tilted frame has angular rate
# 2*sin(7.65 degrees/2) and remains within 19 mm of its centre.
RADIAL = {
    "L01": (12, 7, 7),
    "L02": (10, 4, 2),
    "L03": (10, 10),
    "L04": (15, 20),
    "L05": (10, 10, 10, 0),
    "L06": (10, 10, 10),
    "L07": (10, 10, 0),
    "L08": (20, 20),
    "L09": (10, 2, 2),
    "L10": (10, 10, 6, 6),
    "L11": (10, 6),
    "L12": (10, 1.31),
    "L13": (10, 17),
    "L14": (12, 22),
    "L15": (10, 8),
    "L16": (10, 10, 9, 14, 14, 14),
    "L17": (10, 20, 15),
    "L18": (14, 24, 20),
    "L19": (12, 12, 38, 38),
    "L20": (10, 10, 2.1),
    "L21": (16, 20),
    "L22": (16, 16),
    "L23": (11,),
    "L24": (10, 3),
    "L25": (10, 10, 10, 8, 0),
    "L26": (14, 14),
    "L27": (15, 28),
    "L28": (15, 1),
    "L29": (23,),
    "L30": (15, 0),
}


def bounds(k, run):
    unit = parameter(k, run)
    if unit == "mm":
        # Withdrawing either idler includes angular relief of the teeth.
        return np.array(
            {
                "L05": (0, 9, 9, 1, 1),
                "L07": (0, 0, 0, 1),
                "L20": (0, 0, 0, 1),
                "L22": (0, 0, 1),
                "L25": (0, 0, 16, 16, 3, 1),
            }[k],
            float,
        )
    if unit == "half-step":
        return np.array([0, 9, 5])
    if unit == "path segment":
        return np.array([0, 40, 3.2])
    # Tip displacements. For a positive L23 lift the denominator under
    # the square root is at least NOTE - RADIUS = 1.34. L29 stays within
    # 14 degrees. L17 ramp slope in mm/rad is below 7 between jumps.
    frame = {"L23": 25, "L29": 15}.get(k, 0)
    rates = np.array([frame, *RADIAL[k]], float)
    if k == "L17" and run.mode:
        rates[2:] = [0, 7]
    if k == "L05" and run.mode == 2:
        rates[2:] = 0
    return rates * radians(1)


def divisions(k, run):
    lo, hi = run.start, run.finish
    points = {lo, hi}
    if parameter(k, run) in ("path segment", "half-step"):
        points.update(range(int(lo), int(hi) + 1))
    if k == "L17":
        # One-sided limits at each tooth shoulder. The dynamic drop
        # between those limits is outside this kinematic path.
        for i in range(-17, 18):
            edge = i * PITCH + PICKUP
            if lo < edge < hi:
                points.add(edge)
    return sorted(points)


def sweep(k, root):
    u = lookup[k]
    parts = read_mesh(path(root, k))
    scene = Scene(parts, {0})
    req = fcl.DistanceRequest()
    result = []
    for run in u.runs:
        speed = bounds(k, run)
        assert len(parts) == len(speed)
        pairs = scene.pairs
        # Both turn about the same centre after pickup. Their relative
        # speed is zero for the remainder of this positive stroke:
        # overrun(t,0) prescribes R(t) and R(t - PICKUP) about (0,0)
        # without radial flex. Their relative rotation is R(-PICKUP).
        edges = divisions(k, run)
        todo = [(lo, hi, pairs) for lo, hi in zip(edges, edges[1:])]
        mins = {p: np.inf for p in pairs}
        margins = mins.copy()
        count = {p: 0 for p in pairs}
        while todo:
            lo, hi, pending = todo.pop()
            t = (lo + hi) / 2
            extra = warp(k, t, run.mode)
            scene.pose(u.drive(t, run.mode), [extra] if extra else [])
            split = []
            for i, j in pending:
                a, b = scene.objects[i], scene.objects[j]
                d = fcl.distance(a, b, req, fcl.DistanceResult())
                rate = speed[i] + speed[j]
                if k == "L17" and not run.mode and (i, j) == (1, 3) and lo >= PICKUP:
                    rate = 0.0
                assert np.isfinite(d) and d > 0, (k, run.label, t, i, j, d)
                mins[i, j] = min(mins[i, j], d)
                gap = d - rate * (hi - lo) * 0.5 - 0.001
                count[i, j] += 1
                if gap > 0:
                    margins[i, j] = min(margins[i, j], gap)
                else:
                    if hi - lo < 1e-5:
                        raise ValueError((k, run.label, t, i, j, d, gap))
                    split.append((i, j))
            if split:
                todo.extend([(lo, t, split), (t, hi, split)])
        for i, j in pairs:
            result.append(
                dict(
                    id=k,
                    mode=run.label,
                    a=i,
                    b=j,
                    midpoints=count[i, j],
                    min_sample_mm=round(mins[i, j], 8),
                    min_adjusted_mm=round(margins[i, j], 9),
                )
            )
    return result


def main():
    if not __debug__:
        raise RuntimeError("Run without -O")
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--workers", type=int, default=4)
    args = cli.parse_args()
    root = args.output.resolve()
    out = root / "Checks"
    before = inventory(root)
    assert json.loads((out / "units.json").read_text()) == json.loads(json.dumps(before))
    rows = []
    with ProcessPoolExecutor(args.workers) as pool:
        for k, group in zip(IDS, pool.map(partial(sweep, root=root), IDS), strict=True):
            rows.extend(group)
            print(
                k,
                sum(r["midpoints"] for r in group),
                min(r["min_sample_mm"] for r in group),
                flush=True,
            )
    assert before == inventory(root)
    table(out / "intervals.csv", rows)


if __name__ == "__main__":
    main()
