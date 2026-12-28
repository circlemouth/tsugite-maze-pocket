"""Helical screw, fixed-pin cycloidal reducer and a true offset journal/connecting rod."""

import math as m
from extras.solid import np, g, sh, frame, radial, link, cyl, poly, box, top, cut_bore, solid

PITCH = 4.8
PIN_R = 12.2
ECC = 0.88
ROLLER_R = 1.46
LOBE_COUNT = 7
CRANK_R = 2.25
ROD = 17.9


def thread(z, allowance=0):
    # Rounded single start, lead 4.8. Its steepest slope dr/dz is 0.864.
    phi = np.arange(144) * m.tau / 144
    r = 6.54 + 0.66 * np.cos(m.tau * z / PITCH - phi) + allowance
    return np.column_stack((r * np.cos(phi), r * np.sin(phi)))


def screw(work):
    # Posts limit the sliding nut in both Z directions. The tops expand
    # after 6.86 mm so that the measured guide opening cannot pass.
    extra = ""
    for y in (-13.3, 13.3):
        extra += f"""translate([0,{y},0])rotate_extrude()
            polygon([[0,0],[2.55,0],[2.55,.8],[1.55,2],[1.55,6.86],
                     [2.72,8.16],[2.72,12.6],[13.65,23.6],[0,23.6]]);"""
    body = frame(work, extra=extra, arm=[[(0, -13.3), (0, 13.3)]])
    heights = np.linspace(0, 7.6, 77)
    sleeve = solid(g.solid([(z, thread(z)) for z in heights], [(0, 1.8), (7.6, 1.8)], False))
    spindle = (sleeve + top(7.55, 5.86)) - cut_bore()
    outer = cyl(9.32, 4.6, n=144) + link((0, -13.3), (0, 13.3), 4.36, 4.6)
    cutter = solid(
        g.solid(
            [(z, thread(z, 0.46)) for z in np.linspace(-0.1, 4.8, 50)], [(-0.1, 1), (4.8, 1)], False
        )
    )
    nut = outer - cutter - cyl(2, 5, -0.1)
    for y in (-13.3, 13.3):
        nut -= radial([(-0.1, 3.01), (0.8, 3.01), (2, 2.01), (4.8, 2.01)]).translate([0, y, 0])
    return [body, spindle, nut]


def eccentric(radius, margin=0.0):
    # Input remains on the centre line. Only the outside bearing surface
    # is offset. Its broad end stops the follower at the bed side.
    r, t = 6.25 + margin, 5.22 + margin
    journal = radial([(0, r), (0.8, r), (2, t), (3.6, t)], 128)
    skirt = journal.translate([radius, 0, 0])
    lip = radial([(-0.1, r + 0.45), (0.8, r + 0.45), (2, t + 0.45), (3.32, t + 0.45)], 128)
    return ((skirt + top(3.6, t - 0.04 - radius)) - cut_bore(), lip.translate([radius, 0, 0]))


def cycloid_outline():
    # All 8 roller centres trace the same curve in disc coordinates.
    # Erode it by roller radius plus the running allowance (normal offset).
    a = np.arange(2208) * m.tau / 2208
    c = PIN_R * np.exp(1j * a) - ECC * np.exp((LOBE_COUNT + 1) * 1j * a)
    shape = sh.Polygon(np.column_stack((c.real, c.imag))).buffer(-ROLLER_R - 0.425, quad_segs=24)
    assert shape.geom_type == "Polygon" and not len(shape.interiors)
    return shape.simplify(0.001)


def cycloid(work):
    rim = cyl(14.87, 3.40, n=176) - cyl(13.30, 3.65, -0.1, n=176)
    for a in np.arange(8) * 45:
        rim += cyl(ROLLER_R, 3.4, 0, PIN_R, 0, n=80).rotate([0, 0, a])
    stay = """translate([16.2,0,0])rotate_extrude()
           polygon([[0,0],[2.45,0],[2.45,12.6],[12.65,23.6],[0,23.6]]);"""
    body = frame(work, extra=stay, arm=[[(0, 0), (16.2, 0)]]) + rim
    driver, cut = eccentric(ECC)
    blank = poly(cycloid_outline(), 3.00)
    # One witness hole identifies the orientation after each revolution.
    mark = cyl(1.12, 3.4, -0.1, 8.79, 0, n=68).rotate([0, 0, 180 / LOBE_COUNT])
    disc = (blank - mark).translate([ECC, 0, 0]) - cut
    return [body, driver, disc]


def dovetail(x1, x2, profile):
    # Each profile pair is (Z, half-width). Extrude in X, with no roof.
    path = [[-z, r] for z, r in profile] + [[-z, -r] for z, r in profile[::-1]]
    return poly(path, x2 - x1).rotate([0, 90, 0]).translate([x1, 0, 0])


def slider(work):
    body = frame(work, posts=[(18, 8.70), (18, -8.70)], arm=[[(0, 0), (18, -8.7), (18, 8.7)]])
    rail = box(10.05, -9.65, 25.82, 9.65, 3.2)
    profile = [(0, 4.75), (0.60, 4.75), (1.55, 5.58), (2.50, 4.75), (3.20, 4.75)]
    space = dovetail(
        9.95, 25.95, [(-0.1, 5.2)] + [(z, y + 0.45) for z, y in profile] + [(3.30, 5.2)]
    )
    body += rail - space
    driver, bore = eccentric(CRANK_R, 0.54)
    x = ROD + CRANK_R
    rod = (cyl(8.45, 3.00, 0, CRANK_R, 0, n=136) + box(CRANK_R, -1.0, x, 1.0, 3.00)) - bore
    rod += radial([(0, 3.1), (0.8, 3.1), (1.83, 2.25), (3.00, 2.25)], 88).translate([x, 0, 0])
    shoe = dovetail(-5.04, 5.04, profile)
    shoe -= radial([(-0.2, 3.55), (0.8, 3.55), (1.83, 2.70), (3.5, 2.70)], 88)
    shoe -= poly([(-5.4, -2.25), (0, -1.50), (0, 1.50), (-5.4, 2.25)], 3.6, -0.1)
    return [body, driver, rod, shoe.translate([x, 0, 0])]
