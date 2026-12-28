"""Four-bar transmission, two opposing racks, reversible free play, click and pendulums."""

import math as m
from extras.solid import (
    M,
    np,
    g,
    sh,
    cyl,
    link,
    box,
    poly,
    radial,
    frame,
    slot,
    cut_bore,
    crank,
    pinhole,
    top,
)

RACK_R = 7.2
BAR_R = 8.75
BAR_D = 20.15
ORBIT_R = 9.75
DOG_ANGLE = 53.0


def racks(work):
    # Both racks engage the same pinion at diametrically opposite points.
    p = m.pi * RACK_R / 6
    rack = box(-12.45, 8.93, 12.45, 16.96, 3.15)
    for i in range(-3, 3):
        x = (i + 0.5) * p
        w = p / 4 - 0.165
        a = w - m.tan(g.PA)
        b = w + 1.63 * m.tan(g.PA)
        rack += poly([(x - a, 6.4), (x + a, 6.4), (x + b, 9.03), (x - b, 9.03)], 3.15)
    for sign in (1, -1):
        rack -= slot(sign * 5.95, 12.92, 2.30)
    posts = [(x, y) for x in (-5.95, 5.95) for y in (-12.92, 12.92)]
    body = frame(work, posts=posts, arm=[[(0, 0), *((x * 0.92, y) for x, y in posts)]])
    driver = (poly(g.gear(12, 12, 14.6), 3.4) + top(3.4, 4.6)) - cut_bore()
    return [body, driver, rack, rack.rotate([0, 0, 180])]


def parallelogram(work):
    wheel = (cyl(4.45, 3.4) + top(3.4, 4.45) + crank(90, BAR_R)) - cut_bore()
    bar = link((0, BAR_R), (BAR_D, BAR_R), 1.60, 3.00)
    for x in (0, BAR_D):
        bar += cyl(3.70, 3, 0, x, BAR_R)
        bar -= pinhole().translate([x, BAR_R, 0])
    return [frame(work, BAR_D), wheel, wheel.translate([BAR_D, 0, 0]), bar]


def sector(a, b, r, r0=0):
    phi = np.deg2rad(np.linspace(a, b, 1 + int(m.ceil(b - a))))
    arc = r * np.column_stack((np.cos(phi), np.sin(phi)))
    return np.vstack(([0, 0], arc)) if not r0 else np.vstack((arc, arc[::-1] * r0 / r))


def dog(work):
    # A captive outer ring. Positive and negative rotations pick up
    # different walls of the cutout; no re-engaging teeth are involved.
    stub = radial([(0, 6.8), (0.8, 6.8), (2, 5.8), (3.4, 5.8)])
    tab = poly(sector(-9, 9, 10.24, 4.9), 3.22)
    driver = (stub + tab + top(3.4, 5.8)) - cut_bore()
    wheel = cyl(12.65, 3.0, n=192) + poly([(11, -2.7), (14.63, 0), (11, 2.7)], 3.0)
    wheel -= radial([(-0.1, 7.25), (0.8, 7.25), (2, 6.25), (3.3, 6.25)])
    wheel -= poly(sector(-62, 62, 10.76), 3.4, -0.15)
    for a in (90, 135, 180, 225, 270):
        wheel -= cyl(1.53, 3.5, -0.1, 9.47, 0, n=56).rotate([0, 0, a])
    return [frame(work), driver, wheel]


def saw():
    # A slightly undercut shoulder resists reverse torque. The tip rests
    # on a root flat at export. Positive bed angle raises the pawl.
    points = []
    for j in range(10):
        for angle in np.linspace(0, 36, 37):
            theta = m.radians(95.25 + j * 36 + angle * 37.8 / 36)
            r = 10.58 - 1.58 * min(angle / 24, 1)
            points.append((r * m.cos(theta), r * m.sin(theta)))
    return np.asarray(points)


def spring():
    finger = box(-0.50, 11.35, 16.4, 12.65, 3.15)
    tip = poly([(-0.52, 9.60), (0.21, 9.60), (1.72, 11.64), (-0.50, 11.64)], 3.15)
    return finger + tip


def ratchet(work):
    support = frame(work, posts=[(16, 12)], arm=[[(0, 0), (16, 12)]])
    driver = (poly(saw(), 3.4) + top(3.4, 5.55)) - cut_bore()
    return [support + spring(), driver]


def gondolas(work):
    # The carrier is the driven gear. Each gondola turns freely about a
    # printed pivot and is heavier below that pivot in the vertical plane.
    wheel = cyl(4.40, 3.4) + top(3.4, 4.40)
    weight = sh.Polygon(sector(-149, -31, 4.96)).intersection(sh.box(-4.8, -4.60, 4.8, 1.0))
    weight = weight.buffer(-0.44).buffer(0.44)
    pendant = M.batch_hull([cyl(3.35, 3.02, n=80), poly(weight, 3.02)]) - pinhole()
    # The lower weight has a flat edge to show the vertical orientation.
    group = []
    for a in (90, 210, 330):
        wheel += crank(a, ORBIT_R)
        pos = g.turn(np.array([ORBIT_R, 0]), a)
        group.append(pendant.translate([*pos, 0]))
    return [frame(work), wheel - cut_bore(), *group]
