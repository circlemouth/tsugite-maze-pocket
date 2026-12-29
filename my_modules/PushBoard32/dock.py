"""PushBoard32 desk socket, printable face down. Dimensions in mm."""

import numpy as np
import shapely as sh
from shapely import affinity
from shapely.geometry import Polygon, box
import manifold3d as m

PITCH = 32.0
BOARD = 4.0
SEAT = 54.0
PEG = 11.4
ARM_X = 8.20
CROWN = 8.56


def cs(p):
    p = sh.orient_polygons(p)
    return m.CrossSection([np.asarray(loop.coords)[:-1] for loop in [p.exterior, *p.interiors]])


def ex(p, z0, z1):
    return m.Manifold.extrude(cs(p), z1 - z0).translate([0, 0, z0])


def turn(points, count=160):
    return m.Manifold.revolve(
        m.CrossSection([np.asarray([(r, z) for z, r in points], float)]), count
    )


def spun(points, count=160):
    return turn([(points[0][0], 0), *points, (points[-1][0], 0)], count)


def sq(a, r):
    b = a - r
    return box(-b, -b, b, b).buffer(r, quad_segs=8)


def notch():
    center = sq(8.20, 1.7)
    cut = sh.union_all([box(7.2, -2.65, 12.02, 2.65), box(9.70, -13.85, 13.55, 2.65)])
    arm = sh.union_all([box(10.79, -14.3, 12.25, 1.45), box(ARM_X, -1.48, 11.45, 1.48)])
    hole = sh.union_all(
        [center, *[affinity.rotate(cut - arm, i * 90, origin=(0, 0)) for i in range(4)]]
    )
    hole = hole.buffer(-0.44, quad_segs=6).buffer(0.44, quad_segs=6)
    hole = hole.buffer(0.34, quad_segs=6).buffer(-0.34, quad_segs=6)
    return hole.simplify(0.004)


def board2(col=4, row=4):
    u, v = col * PITCH / 2, row * PITCH / 2
    cells = [
        affinity.translate(notch(), (i - (col - 1) / 2) * PITCH, (j - (row - 1) / 2) * PITCH)
        for i in range(col)
        for j in range(row)
    ]
    return box(-u, -v, u, v) - sh.union_all(cells)


def blend(items):
    return m.Manifold.batch_boolean(items, m.OpType.Add)


def socket_relief():
    # The catch only engages near the rear surface, after gear alignment.
    section = Polygon([(7.8, -0.20), (8.96, -0.20), (8.96, 2.15), (8.20, 3.60), (7.80, 3.60)])
    c = ex(section, -1.96, 1.96).rotate([90, 0, 0])
    return blend([c.rotate([0, 0, deg]) for deg in range(0, 360, 90)])


DEPTH = 12.80


def stand_shape(col, row):
    # Integrated, open-backed ribs. They stand on the desk and carry push loads.
    u, v = col * PITCH / 2, row * PITCH / 2
    rim = box(-u, -v, u, v)
    cells = []
    for i in range(col):
        for j in range(row):
            cx, cy = (i - (col - 1) / 2) * PITCH, (j - (row - 1) / 2) * PITCH
            x0 = cx - 16 + (1.65 if i == 0 else 0.85)
            x1 = cx + 16 - (1.65 if i == col - 1 else 0.85)
            y0 = cy - 16 + (1.65 if j == 0 else 0.85)
            y1 = cy + 16 - (1.65 if j == row - 1 else 0.85)
            cells.append(box(x0 + 1.7, y0 + 1.7, x1 - 1.7, y1 - 1.7).buffer(1.7, quad_segs=5))
    return rim - sh.union_all(cells)


def board(col=4, row=4):
    relief = socket_relief()
    cutters = [
        relief.translate([(i - (col - 1) / 2) * PITCH, (j - (row - 1) / 2) * PITCH, 0])
        for i in range(col)
        for j in range(row)
    ]
    core = ex(board2(col, row), 0, BOARD) - blend(cutters)
    ribs = ex(stand_shape(col, row), BOARD - 0.2, DEPTH)
    return core + ribs


def post(crown=CROWN):
    # Four long corner guides center the unit before the teeth can touch.
    tip = ex(sq(6.0, 1.1), PEG - 0.02, PEG)
    guide = ex(sq(8.0, 1.6), -0.9, 8.75)
    main = m.Manifold.batch_hull([guide, tip])
    # A separate ramp unlocks the thin board flexures on a straight pull.
    ramp = Polygon(
        [(7.58, 3.72), (7.97, 3.88), (crown, 4.63), (crown, 4.82), (7.96, 6.19), (7.58, 6.19)]
    )
    lug = ex(ramp, -1.60, 1.60).rotate([90, 0, 0])
    for deg in range(0, 360, 90):
        main += lug.rotate([0, 0, deg])
    return main - ex(sq(5.00, 1.35), 1.65, PEG + 0.2)
