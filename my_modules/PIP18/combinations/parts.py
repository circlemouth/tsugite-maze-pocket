"""Small, captive mechanical elements. The original v2 forks and teeth stay unscaled."""

from dataclasses import dataclass
from math import atan2, cos, degrees, radians, sin

import numpy as np
from common import scad
from extras.law import IDLE, spin
from extras.solid import M, cut_bore, cyl, g, poly, radial, solid, top

D = 20.15
GAP = 0.46


@dataclass(frozen=True)
class Run:
    label: str = "turn"
    start: float = 0.0
    finish: float = 360.0
    increment: float = 0.5
    mode: int = 0

    def grid(self):
        n = int(np.ceil((self.finish - self.start) / self.increment))
        assert n > 0
        return np.linspace(self.start, self.finish, n + 1)


@dataclass(frozen=True)
class Unit:
    code: str
    family: str
    build: object
    drive: object
    route: str = "through"  # through shaft, forward to axis 2, twin input or end
    span: float = 0
    runs: tuple = (Run(),)
    output_phase: float = 0.0
    branches: tuple = ()

    @property
    def sockets(self):
        if self.branches:
            assert self.route == "switch"
            return [(True, 1, 0.0, 0.0, 180), *self.branches]
        return [(female, index, x, 0.0, angle) for female, index, x, angle in self.ports]

    def port_phase(self, index):
        return self.output_phase if index == 2 or self.route == "start" else 0.0

    @property
    def ports(self):
        # (socket?, shell number, axis coordinate, outward direction)
        if self.route == "start":
            return [(False, 1, 0.0, 0)]
        q = [(True, 1, 0.0, 180)]
        if self.route == "through":
            q.append((False, 1, 0.0, 0))
        elif self.route in ("forward", "twin"):
            assert self.span > 0
            q.append((self.route == "twin", 2, self.span, 0))
        else:
            assert self.route == "end"
        return q


def rot(t, x=0.0, y=0.0):
    return spin(t, (x, y))


def shift(x=0.0, y=0.0, z=0.0):
    return (0.0, x, y, z)


def polar(r, t):
    return np.array([r * cos(radians(t)), r * sin(radians(t))])


def heading(q):
    return degrees(atan2(q[1], q[0]))


def at(obj, x=0.0, y=0.0, z=0.0):
    return obj.translate((float(x), float(y), float(z)))


def turn(obj, t):
    return obj.rotate([0, 0, float(t)])


def rig(work, span=0, route="through", posts=(), extra="", arms=()):
    """Spine with a receiver to the left. Extra posts use v2 slider shoulders.
    All extra strips come from the support cones; none spans open air flat.
    """
    assert (route in ("forward", "twin")) == bool(span)
    body = "spindle(0,0,0);"
    if span:
        body += f"spindle({span},0,0);"
    for x, y in posts:
        body += f"spindle({x},{y},2);"
    strips = ""
    if not arms and posts:
        arms = [[(0, 0), *posts]]
    for group in arms:
        pads = "".join(f"translate([{x},{y},0])cylinder(r=3.40,h=23.2,$fn=48);" for x, y in group)
        strips += f"hull(){{ {pads} }}"
    if strips:
        # Trim only at actual mating faces. On the closed end, a
        # post may need the full width of its supporting arm.
        relief = ""
        if route != "start":
            relief += "translate([-59,-6.86,-.1])cube([50,13.72,24]);"
        if route != "end":
            relief += f"translate([{span + 9},-6.86,-.1])cube([50,13.72,24]);"
        strips = f"difference(){{union(){{{strips}}} {relief}}}"
    cut = fork = ""
    if route in ("forward", "through", "start"):
        cut = f"translate([{span},0,0]) clearance_cut();"
        fork = f"translate([{span},0,0]) male();"
    other = f"translate([{span + 9},0,0]) rotate(180) receiver();" if route == "twin" else ""
    inlet = "translate([-9,0,0])receiver();" if route != "start" else ""
    txt = f"""
    $fn=64;
    intersection(){{
      union(){{{body} {extra}}}
      difference(){{
        union(){{
          difference(){{
            union(){{
              translate([-9,-6.3,0])cube([{18 + span},12.6,23.2]);
              {strips}
            }}
            {cut}
          }}
          {fork}
        }}
        {inlet}
        {other}
      }}
    }}"""
    return solid(scad(work, txt))


def journal(e, angle=0, outer=None, phase=0):
    """Rotor with an eccentric flanged bearing and an unchanged v2 bore."""
    outer = outer if outer else 4.60 + e
    inner = outer - 1.02
    center = polar(e, angle)
    profile = [(0, outer), (0.80, outer), (2.0, inner), (3.56, inner)]
    disk = at(radial(profile, 144), *center)
    return (disk + top(3.53, inner - e - 0.02, phase)) - cut_bore()


def groove(x, y, r, s=0, angle=0, c=GAP, above=3.35):
    """Circular bearing or elongated slot, with clearance throughout the taper."""

    def lozenge(radius, height, z, end=None):
        return M.batch_hull([cyl(radius, height, z, d, 0, end, 112) for d in (-s, s)])

    a, b = r + c, r + c - 1.02
    cut = lozenge(a, 0.96, -0.15) + lozenge(a, 1.2, 0.80, b) + lozenge(b, above - 1.99, 1.99)
    return at(turn(cut, angle), x, y)


def post_hole(x, y, s=0, angle=0):
    return groove(x, y, 2.55, s, angle, 0.48)


def swivel(x=0, y=0, phase=0, r=4.65):
    return at((cyl(r, 3.55) + top(3.52, r, phase)) - cut_bore(), x, y)


def gear(n, b, phase=0, d=D, height=3.35):
    return poly(g.turn(g.gear(n, b, d), phase), height)


def tooth_rotor(n, b, phase=0, d=D):
    return (gear(n, b, phase, d) + top(3.34, 4.40)) - cut_bore()


def face_slot(a, b, r, h=3.0):
    return M.batch_hull([cyl(r, h, 0, *p, n=96) for p in (a, b)])


def primary(t):
    return [IDLE, rot(t)]
