"""Bound the space between samples by point speed, for rigid noncontact pairs."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import combinations
import json
from math import ceil, pi, radians, sqrt
from pathlib import Path
import fcl
import numpy as np
from common import read_mesh
from screen import table
from registry import path
from extras.law import (
    poses,
    SPAN,
    BAR_R,
    RACK_R,
    ORBIT_R,
    ROD,
    CRANK_R,
    PITCH,
    ECC,
    START,
    chain,
    ellipse,
    LOBE_COUNT,
)
from extras.motion_check import window, body, set_pose
from registry import inventory, KEYS, VARIANTS
from variants import with_relays
from joints import neighbors
from examples import arrangement, train_states, train_range


def reach(item, center=(0.0, 0.0)):
    return np.linalg.norm(item[0][:, :2] - center, axis=1).max()


def speeds(key, p):
    """Upper bounds in mm per input radian. Gravity is an imposed orientation."""
    ratio = 1.0
    v = [0.0, reach(p[1])]
    if key in SPAN:
        e = ellipse.ECCENTRICITY
        ratio = (1 + e) / (1 - e) if key == "K03" else 1.0
        v.append(reach(p[2], (SPAN[key], 0)) * ratio)
    if key == "K01":
        v += [RACK_R] * 2
    elif key == "K02":
        v.append(BAR_R)
    elif key == "K04":
        v.append(PITCH / (2 * pi))
    elif key == "K06":
        v.append(ECC + reach(p[2], (ECC, 0)) / LOBE_COUNT)
    elif key == "K07":
        v.append(reach(p[2]))
    elif key == "K08":
        r = CRANK_R
        denom = sqrt(ROD**2 - r**2)
        v.extend((r + reach(p[2], (r, 0)) * r / denom, r + r * r / denom))
    elif key == "K09":
        # Each link's first pin moves at STEP. A link is either parallel
        # to the strand or turns with one sprocket. The path is continuous
        # at the tangent changes, even though the velocity changes there.
        v.extend(chain.STEP + reach(shell, point) for point, shell in zip(START, p[3:]))
    elif key == "K10":
        v.extend([ORBIT_R] * 3)
    assert len(v) == len(p)
    return v, ratio


def variant_speeds(u, parts, adj, relay):
    rates = [0.0, reach(parts[1], (u.axes[0], 0))]
    ratios = [1.0]
    if u.cam:
        slope = sum(abs(a) * n for n, a in zip((1, 3, 5), u.cam))
        if u.family == "F":
            rates.append(slope)
        else:
            # Implicit slot equation. |14 sin(phi)| <= magnitude, and
            # the derivative of the cam term is bounded by slope.
            denom = sqrt(14**2 - u.magnitude**2) - slope
            assert denom > 0
            rates.append(reach(parts[2], (0, -14)) * slope / denom)
    else:
        if u.index:
            n, interval = u.index
            # At most one driver pin engages. Its speed divided by
            # its least distance to the second axis bounds angular speed.
            assert 180 - 360 / n <= min(interval, 360 - interval)
            arm = np.sin(pi / n)
            ratio = arm / (1 - arm)
        else:
            ratio = u.teeth[0] / u.teeth[1]
        ratios.append(ratio)
        rates.append(reach(parts[2], (u.axes[1], 0)) * ratio)
    for _, _, _, _, i in adj:
        rates.extend([0.0, reach(relay[1]) * ratios[i]])
    return rates


def train(middle, root):
    # Propagate the largest instantaneous speed ratio through the second
    # Relay and crank. Upstream of the middle unit the ratio is unity.
    objects, rates = [], []
    scale = 1.0
    for k, _, _ in arrangement(middle, 0):
        parts = read_mesh(path(root, k))
        v, ratio = speeds(k, parts)
        rates.extend(scale * speed for speed in v)
        scale *= ratio
        objects.extend(map(body, parts))
    return intervals(
        "Try6-" + middle,
        objects,
        rates,
        None,
        0,
        train_range(middle),
        0.75,
        partial(train_states, middle),
    )


def assess(key, root):
    if key.startswith("Try6-"):
        return train(key[5:], root)
    parts = read_mesh(path(root, key))
    relay = read_mesh(path(root, "Relay"))
    if key in VARIANTS:
        u = VARIANTS[key]
        sites = neighbors(u)
        rates = variant_speeds(u, parts, sites, relay)
    else:
        rates, ratio = speeds(key, parts)
        sites = [(1, -18.0, 1.0)]
        if key in SPAN:
            sites.append((2, SPAN[key] + 18.0, ratio))
        for _, _, rate in sites:
            rates.extend([0.0, reach(relay[1]) * rate])
    if key == "K05":
        # For the bent beam, every triangle affected by the assumed flex
        # remains east of the entire inlet Relay. Its X coordinate is fixed.
        v, f = parts[0]
        touched = ((v[:, 0] < 13.4) & (v[:, 1] > 9) & (v[:, 2] < 3.2))[f].any(axis=1)
        west = v[f[touched], 0].min()
        east = -18 + max(reach(relay[1]), relay[0][0][:, 0].max())
        assert west - east > 4
    objects = list(map(body, parts + relay * len(sites)))
    intended = {"K05": (0, 1), "K07": (1, 2)}.get(key)

    def transforms(t):
        if key in VARIANTS:
            return with_relays(u, sites, t)
        states = poses(key, t)
        for j, x, _ in sites:
            states.extend([(0.0, x, 0.0, 0.0), (11.25 - states[j][0], x, 0.0, 0.0)])
        return states

    lo, hi, _ = window(key)
    return intervals(
        key, objects, rates, intended, lo, hi, 0.25 if key in VARIANTS else 0.75, transforms
    )


def intervals(key, objects, rates, intended, lo, hi, max_step, transforms):
    assert len(objects) == len(rates)
    pairs = [
        (i, j)
        for i, j in combinations(range(len(objects)), 2)
        if rates[i] + rates[j] > 0 and (i, j) != intended
    ]
    n = ceil((hi - lo) / max_step)
    step = (hi - lo) / n
    minima = np.full(len(pairs), np.inf)
    req = fcl.DistanceRequest()
    for t in lo + (np.arange(n) + 0.5) * step:
        states = transforms(t)
        for obj, p in zip(objects, states, strict=True):
            set_pose(obj, p)
        for q, (i, j) in enumerate(pairs):
            dist = fcl.distance(objects[i], objects[j], req, fcl.DistanceResult())
            assert np.isfinite(dist) and dist > 0, (key, i, j, t, dist)
            minima[q] = min(minima[q], dist)
    # A point travels no farther than speed times half the cell width.
    # Allow another 0.005 mm for numerics, separately from print tolerance.
    rows = []
    for gap, (i, j) in zip(minima, pairs):
        bound = (rates[i] + rates[j]) * radians(step / 2)
        free = gap - bound - 0.005
        assert np.isfinite(free) and free > 0, (key, i, j, gap, bound)
        rows.append(
            dict(
                id=key,
                shell_a=i,
                shell_b=j,
                intervals=n,
                step_deg=round(step, 8),
                speed_sum_mm_rad=round(rates[i] + rates[j], 6),
                closest_sample_mm=round(gap, 6),
                between_mm=round(bound, 6),
                lower_bound_mm=float(free),
            )
        )
    return rows


def main():
    if not __debug__:
        raise RuntimeError("Run without -O")
    p = ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=3)
    args = p.parse_args()
    if args.workers < 1:
        p.error("--workers must be a positive integer")
    root = args.output.resolve()
    output = root / "Checks"
    scope = json.loads((output / "scope.json").read_text())
    assert scope["sha256"] == inventory(root)
    keys = (*KEYS, "Try6-K03", "Try6-K09")
    with ProcessPoolExecutor(args.workers) as pool:
        # Start the two long jobs early. Output order stays independent of timing.
        jobs = {k: pool.submit(assess, k, root) for k in reversed(keys)}
        for k in keys:
            result = jobs[k].result()
            print(
                result[0]["id"], len(result), min(e["lower_bound_mm"] for e in result), flush=True
            )
    assert inventory(root) == scope["sha256"]
    table(output / "sweep.csv", [row for k in KEYS for row in jobs[k].result()])
    table(output / "assembly_sweep.csv", [row for k in keys[-2:] for row in jobs[k].result()])


if __name__ == "__main__":
    main()
