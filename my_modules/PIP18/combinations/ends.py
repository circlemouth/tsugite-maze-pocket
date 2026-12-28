"""An alternative spring-return start and a polar maze with reachable dead ends."""

from math import cos, radians, sin

import numpy as np
import shapely as sh
from extras.solid import box, cut_bore, cyl, poly

from .parts import Run, Unit, at, polar, primary, rig, shift, swivel


def paddle(work):
    # Front stops are part of two separate cantilevers. Only the right
    # side of this unit has a plug. Free room at the left is hand space.
    posts = [(5.76, y) for y in (-13.05, 13.05)]
    extra = "".join(
        f"intersection(){{translate([{x},{y},0]) rotate_extrude()polygon([[0,0],[2.46,0],[2.46,12.6],[13.65,23.6],[0,23.6]]);translate([-15,{6.8 if y > 0 else -27.8},-.2])cube([30,21,25]);}}"
        for x, y in posts
    )
    frame = rig(work, route="start", extra=extra, arms=[[(0, 0), *posts]])
    leaf = box(-11.54, 7.20, 6.72, 8.34, 3.15)
    leaf += box(4.64, 7.26, 6.81, 13.33, 3.15)
    leaf += box(-11.54, 1.93, -9.80, 7.75, 3.15)
    frame += leaf + leaf.mirror([0, 1, 0])
    thumb = cyl(4.33, 3.05, 0, -17.55) - cyl(2.36, 3.48, -0.1, -17.55)
    handle = (
        swivel(r=5.43, phase=11.25) + thumb + box(-14.53, -1.42, -4.91, 1.42, 3.05)
    ) - cut_bore()
    return [frame, handle]


def deflection(t):
    a = radians(abs(t))
    distance = max(0.0, (11.54 * sin(a) + 1.42) / cos(a) - 1.93 + 0.02)
    return (distance if t < 0 else 0.0, distance if t > 0 else 0.0)


def deform(v, values):
    out = v.copy()
    x, y, z = v.T
    u = np.clip((4.75 - x) / 14.55, 0, 1)
    for s, d in zip((1, -1), values):
        active = (s * y > 6.7) | ((x < -9.7) & (s * y > 1.7))
        mask = active & (z < 3.22)
        out[mask, 1] += s * d * (0.5 * u * u * (3 - u))[mask]
    return out


def initiate(t, mode=0):
    return primary(t)


ENDS = [
    Unit(
        "L29",
        "self-centring-paddle",
        paddle,
        initiate,
        "start",
        runs=(Run("push", -14.0, 14.0, 0.125),),
        output_phase=11.25,
    )
]


IN = 6.18
STEP = 3.18
GUIDE = 24.61
ROUTES = {
    "solve": [(0, 0), (96, 0), (96, 1), (-24, 1), (-24, 2), (80, 2)],
    "inner-bay": [(0, 0), (148, 0)],
    "wrong-gate": [(0, 0), (-65, 0), (-65, 1), (-126, 1)],
    "outer-bay": [(0, 0), (96, 0), (96, 1), (135, 1), (135, 2), (119, 2), (244, 2)],
    "past-entry": [(0, 0), (-82, 0), (-65, 0), (-65, 1), (-63, 1)],
    "past-outer": [(0, 0), (96, 0), (96, 1), (-24, 1), (-24, 2), (-75, 2)],
    "past-middle": [(0, 0), (96, 0), (96, 1), (138, 1)],
}


def puzzle(work):
    from extras.axial import dovetail
    from extras.solid import M, top

    def xy(angle, index):
        return polar(IN + index * STEP, -angle)

    arcs = [(0, -82, 148), (1, -126, -63), (1, -24, 138), (2, 119, 244), (2, -75, 80)]
    tracks = [
        sh.LineString([xy(t, i) for t in np.linspace(a, b, 2 * (b - a) + 1)]) for i, a, b in arcs
    ]
    for t, i in [(-65, 0), (96, 0), (135, 1), (-24, 1)]:
        tracks.append(sh.LineString([xy(t, i), xy(t, i + 1)]))
    path = sh.union_all(tracks).buffer(1.178, quad_segs=18)
    # The finish is a distinct wider pocket, with no break in the rim.
    path = sh.union(path, sh.Point(xy(80, 2)).buffer(1.59, quad_segs=32))
    blank = sh.Point(0, 0).buffer(14.95, quad_segs=56) - path
    assert isinstance(blank, sh.Polygon) and len(blank.interiors) == 1
    disk = poly(blank.simplify(0.002), 3.16)
    # Two dimples on the inside edge identify the finish angle.
    for a in (74, 86):
        disk -= at(cyl(0.41, 0.62, -0.08, end=0.03), *polar(4.43, -a))
    rotor = (disk + cyl(3.91, 4.47) + top(4.43, 3.79)) - cut_bore()
    stem = f"""translate([{GUIDE},0,0]) rotate_extrude()
        polygon([[0,2.25],[1.10,2.25],[1.10,5.45],[2.48,6.96],[2.48,12.6],
                 [13.65,23.6],[0,23.6]]);"""
    frame = rig(work, route="end", extra=stem, arms=[[(0, 0), (GUIDE, 0)]])
    frame += dovetail(GUIDE - 1.13, GUIDE + 1.13, [(0, 2.37), (0.8, 2.37), (2, 1.36), (3.15, 1.36)])
    carriage = box(15.40, -4.35, 27.52, 4.35, 3.02)
    carriage -= dovetail(
        GUIDE - 1.61 - 2 * STEP,
        GUIDE + 1.61,
        [(-0.1, 2.83), (0.8, 2.83), (2.0, 1.82), (3.24, 1.82)],
    )
    carriage += box(15.42, -1.25, 16.46, 1.25, 5.16)
    carriage += cyl(0.758, 3.95, 0, IN)
    for x, r in [(IN, 0.758), (15.94, 0.506)]:
        carriage += M.batch_hull([cyl(r, 0.36, 3.56, x), cyl(r, 1.25, 8.72, 11.05)])
    return [frame, rotor, carriage]


def maze(t, mode=0):
    points = list(ROUTES.values())[mode]
    i = min(int(t), len(points) - 2)
    a, k = np.array(points[i]) + (t - i) * np.subtract(points[i + 1], points[i])
    return primary(a) + [shift(x=k * STEP)]


ENDS.append(
    Unit(
        "L30",
        "polar-pin-maze",
        puzzle,
        maze,
        "end",
        runs=tuple(
            Run(label, 0, len(points) - 1, 1 / 160, i)
            for i, (label, points) in enumerate(ROUTES.items())
        ),
    )
)
