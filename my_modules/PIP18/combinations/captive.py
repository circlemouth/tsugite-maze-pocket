"""A closed drum track and a diametral vane sliding inside a fixed race."""

from math import cos, radians, sin

import numpy as np
from extras.axial import dovetail
from extras.planar import sector
from extras.solid import cut_bore, cyl, g, link, poly, radial, solid, top

from .parts import Unit, at, polar, primary, rig, shift

LIFT = 2.60


def drum(work):
    # The groove is lowest beside the follower when printed. Its two
    # flanks positively lift AND return the sleeve on each revolution.
    posts = [(0, -13.83), (0, 13.83)]
    stems = ""
    for x, y in posts:
        stems += f"""translate([0,{y},0])rotate_extrude()
            polygon([[0,0],[2.55,0],[2.55,.8],[1.55,2],[1.55,7.36],
                     [2.70,8.65],[2.70,12.6],[13.65,23.6],[0,23.6]]);"""
    frame = rig(work, extra=stems, arms=[posts])
    phi = np.arange(152) * 2 * np.pi / 152
    center = 2.30 + 0.5 * LIFT * (1 - np.cos(phi))

    def track(z):
        radius = np.minimum(7.62, 5.91 + 0.88 * np.abs(z - center))
        return np.column_stack((radius * np.cos(phi), radius * np.sin(phi)))

    body = solid(
        g.solid([(z, track(z)) for z in np.linspace(0, 7.72, 81)], [(0, 2), (7.72, 2)], False)
    )
    driver = (body + top(7.66, 6.57)) - cut_bore()
    shell = cyl(9.77, 4.6, n=148) + link(*posts, 4.29, 4.60)
    sleeve = shell - cyl(8.10, 5, -0.2, n=152)
    boss = radial([(-0.1, 8.50), (2.3, 6.40), (4.7, 8.50)], n=152)
    sleeve += poly(sector(-9.5, 9.5, 8.90), 4.6) - boss
    for x, y in posts:
        sleeve -= at(radial([(-0.1, 3.02), (0.80, 3.02), (2, 2.02), (4.72, 2.02)]), x, y)
    return [frame, driver, sleeve]


def cam(t, mode=0):
    return primary(t) + [shift(z=LIFT * (1 - cos(radians(t))) / 2)]


FLOAT = 1.65
TIP = 10.98


def vane(work):
    # The entire diametral blade shuttles through the hub's flats. It
    # cannot separate from the hub. Clearance is smallest across the
    # short chord of the eccentric track.
    posts = [(0, FLOAT + s * 15.46) for s in (-1, 1)]
    stator = at(cyl(14.83, 3.16, n=240) - cyl(13.08, 3.42, -0.1, n=240), 0, FLOAT)
    frame = rig(work, posts=posts) + stator
    flank = [(0, 5.36), (0.8, 5.36), (2, 4.35), (3.57, 4.35)]
    boss = dovetail(-4.60, 4.60, flank)
    rotor = (boss + top(3.54, 4.30)) - cut_bore()
    blade = link((-FLOAT, 0), (FLOAT, 0), 8.24, 3.03) + link((-TIP, 0), (TIP, 0), 1.56, 3.03)
    blade -= dovetail(-6.73, 6.73, [(-0.1, 5.82), (0.8, 5.82), (2, 4.81), (3.28, 4.81)])
    return [frame, rotor, blade]


def shuttle(t, mode=0):
    return primary(t) + [(t, *polar(FLOAT * sin(radians(t)), t), 0.0)]


TRACKS = [
    Unit("L12", "positive-return-drum", drum, cam),
    Unit("L13", "eccentric-traversing-vane", vane, shuttle),
]
