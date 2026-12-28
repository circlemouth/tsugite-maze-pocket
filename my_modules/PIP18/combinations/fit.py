"""Capsule estimate for a single common storage centre over the operating envelope."""

from math import ceil, radians

import numpy as np
from common import RULES
from scipy.optimize import minimize
from scipy.spatial import ConvexHull

from . import ends, logic, signals
from .motion import parameter
from .parts import polar
from .spatial import matrix


def hull(v):
    return v[ConvexHull(v).vertices]


def boundary(u, parts):
    k = u.code
    edges = [hull(v) for v, _ in parts]
    clouds = [edges[0]]
    if k in ("L23", "L29"):
        bend, limit = (signals.bend, 0.81) if k == "L23" else (ends.deform, 2.55)
        # A tip travels on a segment, even between two flex samples.
        assert k != "L29" or max(ends.deflection(14)) < limit
        for value in [(limit, 0.0), (0.0, limit)]:
            clouds.append(hull(bend(parts[0][0], value)))
    if k == "L17":
        # The pawls and their flex are inside the unchanging tooth band.
        assert np.linalg.norm(edges[3][:, :2], axis=1).max() > 13.7
    if k == "L06":
        # For independent input phases, enclose the entire bar with
        # circles at its three defining end centres. Translation is
        # bounded by OFFSET in addition to the endpoint radius. Its
        # inclination is at most asin(2*OFFSET / D), under 10 degrees.
        assert 2 * logic.OFFSET / logic.D < np.sin(radians(10))
        for a in np.arange(-10, 10.01, 0.5):
            for d in (0.0, logic.D - 2 * logic.OFFSET, logic.D + 2 * logic.OFFSET):
                xy = np.array([polar(8.235 + logic.OFFSET, t) for t in np.arange(0, 360, 3)])
                for z in (0.0, 3.06):
                    clouds.append(np.column_stack((xy + polar(d, a), np.full(len(xy), z))))
    # Maximum displacement allowance at either side of a sample is 0.14
    # mm. Use a generous 70 mm/radian bound for these mechanisms (the
    # outer radius of the fastest shaft times 26/14 is below 26 mm).
    # The control paths below use different, local parameter units.
    pad = 0.14
    for run in u.runs:
        quantity = parameter(k, run)
        rate = {
            "degree": radians(70.0),
            "mm": 32.0 if k in ("L05", "L25") else 1.0,
            "path segment": 40.0,
            "half-step": 14.0,
        }[quantity]
        n = ceil((run.finish - run.start) * rate / (2 * pad))
        grid = np.linspace(run.start, run.finish, n + 1)
        # Keep every endpoint in a piecewise control program.
        if quantity in ("path segment", "half-step"):
            grid = np.union1d(grid, np.arange(run.start, run.finish + 1))
        for start in range(0, len(grid), 256):
            poses = [u.drive(t, run.mode) for t in grid[start : start + 256]]
            for i, points in enumerate(edges[1:], 1):
                if k == "L06" and i == 3:
                    continue
                states = [q[i] for q in poses]
                rotations = np.array([matrix(q) for q in states])
                offset = np.array([q[1:4] for q in states])
                p = points @ rotations.transpose(0, 2, 1) + offset[:, None, :]
                clouds.append(p.reshape(-1, 3))
    return np.concatenate(clouds), pad


def fit(u, parts):
    points, pad = boundary(u, parts)
    rule = RULES["capsule"]
    limits = (
        np.array([rule["estimated_inner_sphere"], rule["estimated_clear_opening"]])
        - 2 * rule["margin_per_side"]
    )

    def sizes(v, c):
        d = v - c
        radial = d[:, 0] ** 2 + d[:, 1] ** 2
        return radial + d[:, 2] ** 2, radial

    def values(v, c):
        return 2 * (np.sqrt([a.max() for a in sizes(v, c)]) + pad)

    # Small exchange set for centre optimisation. The final inequality
    # is evaluated on every sampled extremum, not just this subset.
    witnesses = np.concatenate((hull(parts[0][0]), points[:: max(1, len(points) // 1400)]))
    center = (points.min(0) + points.max(0)) * 0.5
    for _ in range(10):
        result = minimize(
            lambda c: np.max(values(witnesses, c) / limits),
            center,
            method="Nelder-Mead",
            options={"maxiter": 1200, "xatol": 1.0e-6, "fatol": 1.0e-8},
        )
        center = result.x
        bounds = values(points, center)
        if (bounds <= limits).all() and np.max(bounds - values(witnesses, center)) < 0.012:
            break
        witnesses = np.vstack((witnesses, *[points[a.argmax()] for a in sizes(points, center)]))
    center = np.round(center, 6)
    ball, mouth = values(points, center)
    assert ball < limits[0] and mouth < limits[1], (u.code, center, ball, mouth)
    return dict(
        cx_mm=center[0],
        cy_mm=center[1],
        cz_mm=center[2],
        ball_mm=round(float(ball), 5),
        opening_mm=round(float(mouth), 5),
        pad_mm=pad,
    )
