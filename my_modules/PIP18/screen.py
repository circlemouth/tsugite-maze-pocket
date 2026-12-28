"""The variant gauges reuse the circular, sliding and rocking full-motion envelopes."""

import csv
import numpy as np
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
from common import g, RULES
import plate


def fit(u, parts):
    """Conservative full motion. Optimise a common centre (x,0,z) for both gauges."""
    pts = [parts[0][0]]
    rocker = None
    for i, (v, f) in enumerate(parts[1:], 1):
        if i == 2 and u.cam:
            if u.family == "F":
                for y in (-u.magnitude, u.magnitude):
                    pts.append(v + [0, y - sum(u.cam), 0])
            else:
                # Endpoints plus the stationary maximum on the swept circular arc.
                rocker = v[ConvexHull(v).vertices]
                rel = rocker[:, :2] - [0, -14]
                a = np.arcsin(u.magnitude / 14)
                for ang in [-a, a]:
                    pts.append(np.c_[g.turn(rel, np.rad2deg(ang)) + [0, -14], rocker[:, 2]])
            continue
        x = u.axes[i - 1]
        r = np.linalg.norm(v[:, :2] - [x, 0], axis=1)
        for s in (1, -1):
            pts.append(np.c_[x + s * r, np.zeros(len(r)), v[:, 2]])
    p = np.concatenate(pts)
    p = p[ConvexHull(p).vertices]

    def gauges(q):
        x, z = q
        xy = (p[:, 0] - x) ** 2 + p[:, 1] ** 2
        ball = np.max(xy + (p[:, 2] - z) ** 2)
        mouth = xy.max()
        if rocker is not None:
            delta = np.array([-x, -14])
            d = np.linalg.norm(delta)
            distance = np.linalg.norm(rel, axis=1)
            aligned = rel @ delta >= np.cos(a) * d * distance - 1e-8
            if np.any(aligned):
                far = (d + distance[aligned]) ** 2
                ball = max(ball, np.max(far + (rocker[aligned, 2] - z) ** 2))
                mouth = max(mouth, far.max())
        return 2 * np.sqrt([ball, mouth])

    caps = RULES["capsule"]
    limits = (
        np.array([caps["estimated_inner_sphere"], caps["estimated_clear_opening"]])
        - 2 * caps["margin_per_side"]
    )
    res = minimize(
        lambda q: max(gauges(q) / limits),
        [0.0, 11.0],
        method="Nelder-Mead",
        options={"initial_simplex": [[0, 11], [2, 11], [0, 12]]},
    )
    center = np.round(res.x, 4)
    ball, mouth = gauges(center)
    if not (ball <= limits[0] and mouth <= limits[1]):
        raise ValueError((u.id, "capsule", ball, mouth))
    return dict(cx=center[0], cz=center[1], ball_mm=round(ball, 5), opening_mm=round(mouth, 5))


def check_plate(key, files, path):
    index = {k: i for i, k in enumerate(dict.fromkeys(files), 1)}
    data = {i: plate._read(f) for f, i in index.items()}
    plate._verify(path.read_bytes(), [index[f] for f in files], data)
    return key


def table(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
