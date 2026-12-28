"""Ideal motions in the XY bed coordinate system, angles in degrees."""

from math import asin, cos, degrees, hypot, radians, sin, sqrt
import numpy as np
from common import g
from extras import chain, ellipse
from extras.planar import RACK_R, BAR_R, BAR_D, ORBIT_R, DOG_ANGLE
from extras.axial import PITCH, CRANK_R, ROD, ECC, LOBE_COUNT

SPAN = {"K02": BAR_D, "K03": ellipse.DISTANCE, "K09": chain.SPAN}
SHELLS = dict(zip([f"K{i:02d}" for i in range(1, 11)], [4, 4, 3, 3, 2, 3, 3, 4, 15, 5]))
IDLE = (0.0, 0.0, 0.0, 0.0)
START = chain.pins(0)


def spin(deg, pivot=(0.0, 0.0), shift=(0.0, 0.0)):
    x, y = pivot - g.turn(np.asarray(pivot), deg) + np.asarray(shift)
    return (deg, x, y, 0.0)


def poses(key, t, ring=None):
    """A pose is a spin around the origin followed by an XYZ translation.
    The spring displacement for K05 is handled separately by flex().
    K07 defaults to movement from rest. Supply ring for a reversal.
    """
    a = radians(t)
    u, v = cos(a), sin(a)
    group = [IDLE, (t, 0.0, 0.0, 0.0)]
    if key == "K01":
        group += [(0.0, s * RACK_R * a, 0.0, 0.0) for s in (-1, 1)]
    elif key == "K02":
        group += [spin(t, (BAR_D, 0.0)), (0.0, -BAR_R * v, BAR_R * (u - 1), 0.0)]
    elif key == "K03":
        group += [spin(ellipse.driven(t), (ellipse.DISTANCE, 0.0))]
    elif key == "K04":
        group += [(0.0, 0.0, 0.0, -PITCH * t / 360)]
    elif key == "K06":
        group += [spin(-t / LOBE_COUNT, (ECC, 0.0), (ECC * (u - 1), ECC * v))]
    elif key == "K07":
        theta = np.clip(0.0, t - DOG_ANGLE, t + DOG_ANGLE) if ring is None else ring
        assert abs(theta - t) <= DOG_ANGLE + 1e-5
        group += [(theta, 0.0, 0.0, 0.0)]
    elif key == "K08":
        y = CRANK_R * v
        beta = -degrees(asin(y / ROD))
        dx = CRANK_R * (u - 1)
        group += [
            spin(beta, (CRANK_R, 0.0), (dx, y)),
            (0.0, dx + sqrt(ROD**2 - y * y) - ROD, 0.0, 0.0),
        ]
    elif key == "K09":
        group += [spin(t, (chain.SPAN, 0.0))]
        q = chain.pins(t)
        for i, (p, r) in enumerate(zip(START, q)):
            j = (i + 1) % len(q)
            phi = chain.heading(q[j] - r) - chain.heading(START[j] - p)
            assert abs(hypot(*(q[j] - r)) - chain.STEP) < 1.0e-9
            group += [spin(phi, p, r - p)]
    elif key == "K10":
        for theta in (90, 210, 330):
            p = g.turn(np.array([ORBIT_R, 0]), theta)
            group.append((0.0, *(g.turn(p, t) - p), 0.0))
    else:
        assert key == "K05", key
    assert len(group) == SHELLS[key]
    return group


def move(vertices, pose):
    angle, dx, dy, dz = pose
    xy = g.turn(vertices[:, :2], angle) + [dx, dy]
    return np.column_stack((xy, vertices[:, 2] + dz)) if vertices.shape[1] == 3 else xy


def flex(xy, delta):
    """Cantilever approximation with a stiff tip. Not a force calculation."""
    out = xy.copy()
    q = np.clip((13.40 - xy[:, 0]) / 13.20, 0, 1)
    patch = xy[:, 1] > 9
    if xy.shape[1] == 3:
        patch &= xy[:, 2] < 3.2
    out[:, 1] += patch * delta * 0.5 * q * q * (3 - q)
    return out
