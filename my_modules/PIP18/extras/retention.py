"""Straight-pull obstruction and take-up probes on the final triangle meshes."""

import numpy as np
from common import read_mesh
from extras.motion_check import set_pose, clash, body
from registry import path, VARIANTS
from extras.law import spin
from extras.law import IDLE, SHELLS, ORBIT_R
from common import g


def test_pull(parts, ids):
    others = sorted(set(range(len(parts))) - set(ids))

    def obstruction(dz):
        for i in ids:
            set_pose(parts[i], (0.0, 0.0, 0.0, dz))
        return next((j for i in ids for j in others if clash(parts[i], parts[j])), None)

    result = []
    assert obstruction(0.0) is None
    for sign in [-1, 1]:
        # Find the first sampled obstruction, then bracket that particular
        # transition to 0.0001 mm. Do not infer a force or an exact stop.
        for step in range(1, 201):
            hi = step * 500
            if obstruction(sign * hi / 10000) is None:
                continue
            lo = hi - 500
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if obstruction(sign * mid / 10000) is None:
                    lo = mid
                else:
                    hi = mid
            target = obstruction(sign * hi / 10000)
            assert target is not None and obstruction(sign * lo / 10000) is None
            result.extend([lo / 10000, hi / 10000, target])
            break
        else:
            raise ValueError(("axial stop not found", ids, sign))
        for i in ids:
            set_pose(parts[i], IDLE)
    return result


def take_up(parts, sign, center):
    """Rotate the first gear alone. Which unmoved shell does it encounter?"""
    for step in range(1, 1201):
        angle = sign * step / 10.0
        set_pose(parts[1], spin(angle, (center, 0.0)))
        hit = next((i for i, p in enumerate(parts) if i != 1 and clash(parts[1], p)), None)
        if hit is not None:
            set_pose(parts[1], IDLE)
            return round(angle, 1), hit
    raise ValueError("No contact within 120 degrees")


def mass_center(part):
    v, f = part
    a, b, c = v[f].transpose(1, 0, 2)
    weights = np.einsum("ij,ij->i", a, np.cross(b, c))
    return (weights @ (a + b + c)) / (4 * weights.sum())


def retention(key, root):
    meshes = read_mesh(path(root, key))
    b = [body(p) for p in meshes]
    assert len(b) == SHELLS.get(key, 3)
    groups = [[i] for i in range(1, len(b))]
    # Include all non-fixed parts together. For the chain also shift the
    # entire loop while leaving both sprockets on their bearings.
    groups.append(list(range(1, len(b))))
    if key == "K09":
        groups.append(list(range(3, len(b))))
    rows = []
    for group in dict.fromkeys(tuple(a) for a in groups):
        down_free, down, low, up_free, up, high = test_pull(b, group)
        name = " ".join(map(str, group))
        rows.append(
            dict(
                id=key,
                shells=name,
                minus_free_mm=down_free,
                minus_hit_mm=down,
                minus_stop=low,
                plus_free_mm=up_free,
                plus_hit_mm=up,
                plus_stop=high,
            )
        )
    center = VARIANTS[key].axes[0] if key in VARIANTS else 0.0
    a, i = take_up(b, -1, center)
    c, j = take_up(b, 1, center)
    if key == "K05":
        assert -0.1 > a > -4 and 10 < c < 18 and i == j == 0
    else:
        assert i > 1 and j > 1, (key, i, j)
    if key == "K10":
        # The CAD centre is for uniform, solid density, not a sliced mass.
        for idx, angle in enumerate((90, 210, 330), 2):
            pivot = g.turn(np.array([ORBIT_R, 0]), angle)
            com = mass_center(meshes[idx])[:2] - pivot
            # Direction at minimum potential for a frictionless pin.
            phi = np.rad2deg(np.arctan2(-com[0], -com[1]))
            rest = g.turn(com, phi)
            assert abs(phi) < 0.01 and abs(rest[0]) < 1e-8 and rest[1] < -1.1
            for da in (-5, 5):
                assert g.turn(rest, da)[1] > rest[1]
    return rows, dict(id=key, neg_deg=a, neg_hit=i, pos_deg=c, pos_hit=j)
