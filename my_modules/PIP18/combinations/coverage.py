"""Extra phase grids and off-centre retention checks for moveable carriers."""

from itertools import product

import numpy as np

from . import differential, links, logic
from .interfaces import pull
from .motion import connect, rigged
from .parts import primary, rot, shift
from .spatial import transform


def phases(u, root):
    def locked(a, b):
        return primary(a) + [rot(b, u.span), shift()]

    fn = {
        "L06": logic.compare,
        "L07": locked,
        "L16": differential.relative,
        "L20": links.higher,
    }.get(u.code)
    if fn is None:
        return []
    scene = rigged(u, root)
    angles = range(0, 360, 10)
    for a, b in product(angles, repeat=2):
        scene.pose(connect(u, fn(a, b)), [])
        scene.check(u.code, "independent inputs", (a, b))
    return [
        dict(
            id=u.code,
            step_deg=angles.step,
            poses=len(angles) ** 2,
            pairs=len(scene.pairs),
            intersections=0,
        )
    ]


def captures(u, parts):
    tests = [("as-printed", parts)]
    programs = {
        "L05": (1,),
        "L07": (2,),
        "L12": (0,),
        "L22": (2,),
        "L25": (1,),
        "L27": (0,),
        "L28": (0,),
        "L30": (0,),
    }
    for i in programs.get(u.code, ()):
        run = u.runs[i]
        for t in [run.start, run.finish] if u.code != "L12" else [180]:
            if t == 0:
                continue
            poses = u.drive(t, run.mode)
            tests.append(
                (
                    f"{run.label} {t:.6g}",
                    [(transform(v, q), f) for (v, f), q in zip(parts, poses, strict=True)],
                )
            )
    out = []
    for name, raw in tests:
        for row in pull(u, raw):
            out.append(dict(**row, state=name))
    return out


def neutral(u, parts):
    """Circumscribe the complete tooth tips over the idler height.

    For neutral use a phase-independent bound, even if the free output
    takes up an arbitrary angle. Include clipped edges of taller gears.
    """
    from . import drive, junction

    if u.code == "L05":
        idler, pivot = 3, (drive.MID, drive.Y)
        center = (drive.MID, drive.Y + drive.OFF)
        wheels = [(1, (0, 0)), (2, (drive.D, 0))]
    elif u.code == "L25":
        idler, pivot = 4, (junction.ID, 0)
        center = pivot
        wheels = [(i, (junction.AX, s * junction.AY)) for i, s in ((2, 1), (3, -1))]
    else:
        return []
    v, _ = parts[idler]
    z = v[:, 2].max()
    radius = np.linalg.norm(v[:, :2] - pivot, axis=1).max()
    rows = []
    for i, xy in wheels:
        v, f = parts[i]
        a, b = v[f.ravel()], v[np.roll(f, -1, axis=1).ravel()]
        cut = (a[:, 2] <= z) & (b[:, 2] > z)
        p, q = a[cut], b[cut]
        points = p + (q - p) * ((z - p[:, 2]) / (q[:, 2] - p[:, 2]))[:, None]
        envelope = np.vstack([points, v[v[:, 2] <= z]])
        tip = np.linalg.norm(envelope[:, :2] - xy, axis=1).max()
        span = np.linalg.norm(np.subtract(xy, center))
        gap = span - radius - tip
        assert gap > 0, (u.code, i, gap)
        rows.append(
            dict(
                id=u.code,
                shaft=i,
                idler=idler,
                z_max_mm=z,
                idler_radius_mm=round(radius, 6),
                tooth_radius_mm=round(tip, 6),
                distance_mm=round(span, 6),
                free_mm=round(gap, 6),
            )
        )
    return rows
