"""Place a standard Relay on every available port simultaneously."""

from contextlib import redirect_stdout
from itertools import combinations
from io import StringIO
import numpy as np
import shapely as sh
from common import g
from kinematics import section
import snap_check


def place(block, ang, x, y):
    e, lo, hi = block
    a = e.copy()
    a[..., :2] = g.turn(e[..., :2], ang) + [x, y]
    return a, lo, hi


def neighbors(u):
    result = []
    if u.has_input:
        result.append(("in", u.axes[0] - 18, 0, 0, 0))
    for i, (axis, ang) in enumerate(u.ports):
        dx, dy = np.rint(g.turn(np.array([18, 0]), ang))
        result.append((f"out{i + 1}", dx + u.axes[axis], dy, ang, axis))
    return result


def joint_gap(blocks, u, relay):
    base = blocks[0]
    female = place(relay[0], 0, -9, 0)
    records = []
    layout = neighbors(u)
    for key, x, y, ang, i in layout:
        if key == "in":
            a, b = relay[0], place(base, 0, -9 - u.axes[0], 0)
        else:
            dx, dy = g.turn(np.array([-u.axes[i], 0]), -ang)
            a, b = place(base, -ang, dx, dy), female
        # The stock row probe measures the outermost positive Y. Restrict
        # only that probe to the fork under test so adjacent forks are not
        # mistaken for its lobes. All frame/solid tests keep the full mesh.
        edges, lo, hi = a
        near = np.abs(edges[..., 1]).min(axis=(1, 2)) < 9
        a = edges[near], lo[near], hi[near]
        with redirect_stdout(StringIO()):
            travel = snap_check.inspect(a, b)
        records.append(
            dict(
                id=u.id,
                port=key,
                angle_deg=180 if key == "in" else ang,
                center_x=x,
                center_y=y,
                socket_gap_mm=round(-travel[0], 5),
                withdrawal_mm=round(0.01 * np.flatnonzero(travel > 0)[0], 2),
                deflection_mm=round(travel.max(), 4),
            )
        )
    mates = [place(relay[0], theta, x, y) for key, x, y, theta, i in layout]
    worst = 0.0
    for z in np.arange(0.1, 23.61, 0.2):
        profiles = [section(block, z) for block in [base, *mates]]
        for a, b in combinations(profiles, 2):
            worst = max(worst, a.intersection(b).area)
    assert worst < 0.0001, (u.id, "frame", worst)
    for r in records:
        r["worst_frame_area_mm2"] = round(worst, 8)
    return records


def shaft_check(u, blocks):
    """Minimum bearing capture on one side, with nominal axes concentric."""
    base = section(blocks[0], 0.1)
    centers = [(x, 0) for x in u.axes]
    if u.cam:
        centers.extend([(0, -14)] + ([(0, 14)] if u.family == "F" else []))
    values = []
    for j, (x, y) in enumerate(centers):
        center = sh.Point(x, y)
        assert base.contains(center)
        # The fork root trims a chord of the cap. The cap is retained by
        # its full transverse width, not by the clipped edge.
        post = next(v for v in sh.get_parts(base) if v.contains(center))
        widths = np.ptp(sh.get_coordinates(post), axis=0)
        slot = u.family == "F" and j > 0
        cap = widths[0] / 2 if slot else widths.max() / 2
        ring = section(blocks[min(j + 1, 2)], 2.3)
        opening = sh.Point(x, y + (sum(u.cam) if u.family == "F" and j else 0))
        assert not ring.intersects(opening)
        hole = next(
            h
            for poly in sh.get_parts(ring)
            for h in poly.interiors
            if sh.Polygon(h).contains(opening)
        )
        coords = sh.get_coordinates(hole) - sh.get_coordinates(opening)[0]
        neck = abs(coords[:, 0]).max() if slot else np.linalg.norm(coords, axis=1).max()
        values.append(cap - neck)
    assert min(values) > 0.15, (u.id, values)
    return round(min(values), 5)
