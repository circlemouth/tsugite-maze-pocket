"""Geometric checks, independent of the rendering and the slicing pipeline."""

import numpy as np
import shapely as sh
from inventory import g, S
from extras.solid import solid
from hardware import contact
from couplers import LINKS, profile
from dock import SEAT, DEPTH
from verify_motion import get
from socket_checks import same_post


def shape(folder, k):
    parts = get(folder, k)
    for v, f in parts:
        assert np.isfinite(v).all() and abs(v[:, 2].min()) < 1e-5, (k, v[:, 2].min())
        obj = solid((v, f))
        assert obj.volume() > 0.0 and len(obj.decompose()) == 1, (k, obj.status())
        a, b, c = v[f].transpose(1, 0, 2)
        assert np.all(np.linalg.norm(np.cross(b - a, c - a), axis=1) > 0.0)
    return len(parts)


def check_seating(folder, k):
    board = solid(get(folder, "Grid11")[0])
    housing = solid(get(folder, k)[0])
    if k == "Join":
        posts = [(-16.0, 0.0), (16.0, 0.0)]
        height = 4.20
    else:
        posts = [d for _, d in contact(k)[1]]
        height = SEAT

    for dx, dy in posts if k == "Join" else posts[:1]:
        same_post(folder, housing, dx, dy, height)
    for dx, dy in posts:
        over = (housing ^ board.translate([dx, dy, height])).volume()
        assert abs(over) < 0.0001, (k, dx, dy, over)
    remaining = height + DEPTH - housing.bounding_box()[-1]
    assert np.isclose(remaining, 1.4, atol=0.0001)
    return len(posts), round(remaining, 4)


def rotated(contour, t):
    c, s = np.cos(np.deg2rad(t)), np.sin(np.deg2rad(t))
    return np.matmul(contour, np.stack([c, s, -s, c], axis=1).reshape(-1, 2, 2))


def contact_gap(near, far, delta, left_angles, right_angles):
    a = sh.polygons(rotated(near, left_angles))
    b = sh.polygons(rotated(far, right_angles) + delta)
    gap = sh.distance(a, b)
    assert gap.min() > 0.3 and gap.max() < 0.85, (gap.min(), gap.max())
    # Block either sign of a large unaccompanied turn. Freewheeling
    # gears that happen not to intersect on the driven path fail here.
    for sign in (-1.0, 1.0):
        jam = sh.polygons(rotated(near, left_angles + sign * 6.0))
        assert np.all(sh.intersects(jam, b)), (sign, sh.distance(jam, b).max())
    return np.round([gap.min(), gap.max()], 5).tolist()


def links():
    result = {}
    ts = np.linspace(0.0, 22.5, 361)
    wheel = g.gear(16, 16, 18.0) * S
    for code, p in LINKS.items():
        assert not p.teeth % 2
        link = profile(p.teeth, p.gap) * S
        result[code] = contact_gap(wheel, link, [p.gap, 0.0], ts, (180 - 16 * ts) / p.teeth)
    # The upper branch has two unlike idlers touching each other.
    a, b = LINKS["RB"], LINKS["RA"]
    gap = np.array([32.0, 0.0]) - a.offset - b.offset
    result["RB-RA"] = contact_gap(
        profile(a.teeth, a.gap) * S,
        profile(b.teeth, b.gap) * S,
        gap,
        a.spin(ts),
        b.spin(11.25 - ts) + 180,
    )
    return result
