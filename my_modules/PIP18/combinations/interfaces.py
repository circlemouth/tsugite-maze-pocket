"""Inspect all 57 joint seats, drive profiles, and basic axial retention on STL."""

from contextlib import redirect_stdout
from io import StringIO
from itertools import combinations

import layers
import manifold3d as man
import numpy as np
import shapely as sh
import snap_check
from common import g, read_mesh
from extras.motion_check import body
from extras.retention import test_pull
from extras.solid import solid
from joints import place
from kinematics import section

from .generate import path


def neighbor(port):
    female, i, x, y, angle = port
    assert angle in (0, 180)
    return (180 if female and angle == 0 else 0, x + (18 if angle == 0 else -18), y)


def frame_overlap(items):
    """Intersect every pair of STL frames, including non-neighbours.

    The flush X faces can differ by the last place of a binary STL float.
    For any overlap check its thickness as well as its volume.
    """
    shapes = [solid(mesh).rotate([0, 0, phi]).translate([x, y, 0]) for mesh, phi, x, y in items]
    assert all(s.status() == man.Error.NoError and s.volume() > 0 for s in shapes)
    volume = width = 0.0
    for a, b in combinations(shapes, 2):
        common = a ^ b
        assert common.status() == man.Error.NoError
        volume = max(volume, abs(common.volume()))
        for piece in common.decompose():
            lo, _, _, hi, _, _ = piece.bounding_box()
            width = max(width, hi - lo)
    assert volume < 0.00002 and width < 0.000002, (volume, width)
    return dict(overlap_mm3=round(volume, 10), overlap_x_mm=round(width, 10))


def joints(u, root):
    blocks = layers.shells(str(path(root, u.code)))
    base = blocks[0]
    relay = layers.shells(str(path(root, "Relay")))[0]
    mates = [base]
    rows = []
    sizes = [(read_mesh(path(root, u.code))[0], 0, 0.0, 0.0)]
    link = read_mesh(path(root, "Relay"))[0]
    for port in u.sockets:
        socket, index, x, y, angle = port
        phi, cx, cy = neighbor(port)
        mates.append(place(relay, phi, cx, cy))
        if socket:
            a = relay
            theta = 180 - angle
            dx, dy = g.turn(np.array([-x, -y]), theta)
            b = place(base, theta, dx - 9, dy)
        else:
            assert angle == 0
            a = place(base, 0, -x, -y)
            b = place(relay, 0, -9, 0)
        # Limit the ridge detector to the port in question, as in the v2
        # joint tests. The following interference test uses complete frames.
        edges, lo, hi = a
        keep = np.abs(edges[..., 1]).min(axis=(1, 2)) < 5.5
        with redirect_stdout(StringIO()):
            travel = snap_check.inspect((edges[keep], lo[keep], hi[keep]), b)
        assert abs(travel.max() - 0.29) < 0.001
        assert np.flatnonzero(travel > 0)[0] == 7
        phase = u.port_phase(index)
        outer = section(blocks[index], 11.9)
        assert isinstance(outer, sh.Polygon)
        expected = sh.Polygon(g.turn(g.gear(16, 16, 18), phase) + [x, y])
        error = sh.hausdorff_distance(expected.exterior, outer.exterior, densify=0.5)
        assert error < 0.001, (u.code, index, error)
        sizes.append((link, phi, cx, cy))
        rows.append(
            dict(
                id=u.code,
                port=len(rows) + 1,
                shell=index,
                kind="socket" if socket else "fork",
                x_mm=x,
                y_mm=y,
                angle_deg=angle,
                phase_deg=phase,
                relay_x_mm=cx,
                relay_y_mm=cy,
                relay_rotation=phi,
                profile_mm=round(error, 8),
                seated_mm=round(-travel[0], 6),
                first_withdrawal_mm=0.07,
                travel_mm=round(travel.max(), 5),
            )
        )
    # Compare to the complete two- or three-neighbour assembly, including
    # all off-axis supports. Snap seats alone do not establish this.
    worst = 0.0
    for z in np.arange(0.1, 23.61, 0.2):
        planes = [section(b, z) for b in mates]
        for a, b in combinations(planes, 2):
            worst = max(worst, a.intersection(b).area)
    assert worst < 0.0001, (u.code, "frame", worst)
    overlap = frame_overlap(sizes)
    for row in rows:
        row.update(sampled_frame_mm2=round(worst, 8), **overlap)
    return rows


def pull(u, parts):
    """Obstruction to straight extraction along Z, not force or wear."""
    fixed = list(map(body, parts))
    groups = [(i,) for i in range(1, len(parts))] + [tuple(range(1, len(parts)))]
    if u.code == "L16":
        groups.extend([(4, 5, 6), (3, 4, 5, 6)])
    if u.code in ("L05", "L25"):
        groups.append((len(parts) - 2, len(parts) - 1))
    rows = []
    for group in dict.fromkeys(groups):
        lo, d, f, hi, a, b = test_pull(fixed, group)
        assert lo > 0 and hi > 0
        rows.append(
            dict(
                id=u.code,
                shells=" ".join(map(str, group)),
                minus_free_mm=lo,
                minus_hit_mm=d,
                minus_target=f,
                plus_free_mm=hi,
                plus_hit_mm=a,
                plus_target=b,
            )
        )
    return rows
