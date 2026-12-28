"""One mechanically selected lane at a time. Three v2 ports, with a true neutral."""

from math import sqrt

from extras.axial import dovetail
from extras.law import spin
from extras.solid import box, poly, radial, scad, solid

from .parts import (
    Run,
    Unit,
    at,
    gear,
    groove,
    heading,
    primary,
    rot,
    shift,
    tooth_rotor,
)

AX = 16.20
AY = 12.82
ID = 11.55
GUIDE = 26.21
APPROACH = sqrt(ID**2 - (AX - ID) ** 2)
TRAVEL = AY - APPROACH


def bed(work):
    # Keep the same cone, clearances, forks and receiver as path_frame.
    frame = solid(
        scad(
            work,
            f"""
    $fn=64;
    module outlets() {{
        for (s=[-1,1])translate([{AX},s*{AY},0]) children();
    }}
    intersection(){{
        union(){{
          spindle(0,0,0);
          outlets() spindle(0,0,0);
          intersection(){{ translate([-40,-6.48,0])cube([80,12.96,25]); translate([{GUIDE},0,0])rotate_extrude()
            polygon([[0,2.55],[1.54,2.55],[1.54,3.75],[2.50,4.85],[2.50,12.6],[13.65,23.6],[0,23.6]]); }}
        }}
        difference(){{
          union(){{
            difference(){{
              union(){{
                translate([-9,-6.3,0])cube([18,12.6,23.2]);
                hull(){{
                    cylinder(r=5,h=23.2);
                    outlets() cylinder(r=5,h=23.2);
                }}
                outlets()translate([-6,-6.3,0])cube([15,12.6,23.2]);
                translate([{AX - 3},-12,0])cube([12,24,23.2]);
                translate([{GUIDE - 3.12},-3.4,0])cube([6.24,6.8,23.2]);
              }}
              outlets()clearance_cut();
            }}
            outlets()male();
          }}
          translate([-9,0,0])receiver();
        }}
    }}
    """,
        )
    )
    # Shoulders face across the direction of travel. A shoulder along
    # the long slot would fail to retain the carriage and idler as a pair.
    post = dovetail(-1.74, 1.74, [(0, 2.47), (0.82, 2.47), (2, 1.55), (3.36, 1.55)])
    return frame + at(post.rotate([0, 0, 90]), GUIDE)


def carrier():
    axle = at(
        radial([(0, 2.01), (0.8, 2.01), (2, 1.0), (3.65, 1.0), (4.69, 1.98), (5.83, 1.98)]), ID
    )
    guide = box(GUIDE - 4.0, -5.88, GUIDE + 3.96, 5.88, 3.06)
    reach = TRAVEL + 2.22
    slot = dovetail(-reach, reach, [(-0.12, 2.95), (0.82, 2.95), (2.0, 2.03), (3.3, 2.03)])
    guide -= at(slot.rotate([0, 0, 90]), GUIDE)
    guide += box(19.95, -1.32, GUIDE - 3.03, 1.32, 5.43)
    # Low V bridge. Keep the apex between the two expanding top gears.
    web = [
        (11.48, 3.46),
        (12.23, 3.46),
        (16.06, 7.46),
        (20.02, 3.46),
        (20.64, 3.46),
        (20.64, 4.58),
        (16.48, 8.37),
        (15.66, 8.37),
        (11.48, 4.34),
    ]
    beam = at(poly(web, 1.32).rotate([90, 0, 0]), 0, 0.66)
    return axle + guide + beam


def target(s, y):
    angle = heading([AX - ID, s * AY - y])
    planet = heading([ID, y]) * 22 / 10
    return 180 + angle + 180 / 12 - (180 + 180 / 10 + planet - angle) * 10 / 12


def switch(work):
    pocket = gear(10, 12, 180 + 180 / 10, d=ID, height=3.0) - groove(0, 0, 2.01)
    wheels = [at(tooth_rotor(12, 10, target(s, s * TRAVEL), ID), AX, s * AY) for s in (1, -1)]
    return [bed(work), tooth_rotor(12, 10, d=ID), *wheels, at(pocket, ID), carrier()]


def route(t, mode=0):
    # Select with all connected trains free to back-drive. Angular
    # corrections allow the teeth to roll into mesh on either side.
    y = [0.0, t, TRAVEL, -TRAVEL][mode]
    a = 0 if mode == 1 else t
    i = heading([ID, y]) * 22 / 10 - 1.2 * a
    q = primary(a)
    for s in (1, -1):
        angle = 0
        if s * y > 0:
            angle = a + (target(s, y) - target(s, s * TRAVEL)) * min(1, abs(y) / 0.46)
        q.append(rot(angle, AX, s * AY))
    return q + [spin(i, (ID, 0), (0, y)), shift(y=y)]


JUNCTION = Unit(
    "L25",
    "three-position-distributor",
    switch,
    route,
    "switch",
    AX,
    (
        Run("neutral"),
        Run("select-mm", -TRAVEL, TRAVEL, 0.025, 1),
        Run("lane-a", mode=2),
        Run("lane-b", mode=3),
    ),
    0,
    ((False, 2, AX, AY, 0), (False, 3, AX, -AY, 0)),
)
