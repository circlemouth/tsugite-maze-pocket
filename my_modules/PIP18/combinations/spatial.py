"""A true 3D nutating plate. The off-axis bore is a surface of revolution."""

from math import cos, radians, sin

import fcl
import numpy as np
from extras.solid import cut_bore, cyl, link, radial, top

from .parts import Run, Unit, at, polar, primary, rig

BETA = 7.65
LEVEL = 2.98
GUIDE = 14.12


def race(extra):
    profile = [(-7.0, 6.94), (-1.91, 6.94), (-0.23, 5.87), (0.23, 5.87), (1.91, 6.94), (7.0, 6.94)]
    return at(radial([(h, r + extra) for h, r in profile], 160).rotate([0, BETA, 0]), z=LEVEL)


def wobble(work):
    # The tilt journal holds the plate in Z. Its outrigger runs around
    # a straight post and prevents the plate from following shaft yaw.
    stem = f"""translate([0,{GUIDE},0]) rotate_extrude()
             polygon([[0,0],[1.62,0],[1.62,10.66],[2.45,11.63],
                      [2.45,12.6],[13.65,23.6],[0,23.6]]);"""
    frame = rig(work, extra=stem, arms=[[(0, 0), (0, GUIDE)]])
    drum = (race(0) ^ cyl(10, 7.43)) + top(7.41, 5.65)
    height = 5.75
    deck = cyl(9.50, height, n=152)
    for a in (0, 90, 180, 270):
        end = GUIDE if a in (90, 270) else 8.14
        pad = 3.94 if a in (90, 270) else 2.36
        deck += link(polar(7.63, a), polar(end, a), pad, height)
    deck -= cyl(2.81, 6.12, -0.1, 0, GUIDE)
    deck -= cyl(1.32, 6.12, -0.1, 0, -GUIDE)
    return [frame, drum - cut_bore(), deck - race(0.51)]


def zmat(t):
    c, s = cos(radians(t)), sin(radians(t))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def tilt(t, mode=0):
    # Rx and Ry cannot be replaced by two independent height changes.
    c, s = cos(radians(BETA)), sin(radians(BETA))
    ry = np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])
    rz = zmat(t)
    orientation = rz @ ry @ rz.T @ ry.T
    centre = np.array([0.0, 0.0, LEVEL])
    delta = centre - orientation @ centre
    return primary(t) + [(0.0, *delta, *orientation.ravel())]


def matrix(q):
    return zmat(q[0]) if len(q) == 4 else np.asarray(q[4:], float).reshape(3, 3)


def transform(points, q):
    return points @ matrix(q).T + q[1:4]


def position(obj, q):
    obj.setTransform(fcl.Transform(matrix(q), np.asarray(q[1:4], float)))


SPACE = [Unit("L24", "nutating-tilt-ring", wobble, tilt, runs=(Run(increment=0.25),))]
