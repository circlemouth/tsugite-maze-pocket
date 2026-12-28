"""Sample exported triangle meshes in 3D, including both adjacent Relay drives."""

from itertools import combinations
from math import radians, cos, sin
import numpy as np
import fcl
import shapely as sh
from common import read_mesh
from kinematics import section
from registry import path
from extras.law import SHELLS, SPAN, poses, flex, move
from extras.planar import DOG_ANGLE
import layers


def window(key):
    # Only the part of a cycle needed to cover repeated, identical teeth
    # and links is sampled. K09 has alternating links, so use two pitches.
    return {
        "K01": (-18, 18, 0.1),
        "K02": (-25, 25, 0.1),
        "K04": (-150, 0, 0.25),
        "K05": (0, 36, 0.05),
        "K07": (-413, 413, 0.25),
        "K09": (-30, 90, 0.25),
    }.get(key, (0, 360, 0.25))


def flexure(blocks):
    """Pawl section in the plane of the saw. Its tip contacts the ramp."""
    pawl = section(blocks[0], 0.3).intersection(sh.box(-2, 8, 14, 15))
    shape = section(blocks[1], 0.3)

    def rise(angle):
        drive = sh.transform(shape, lambda v: move(v, (angle, 0, 0, 0)))

        def hits(d):
            return drive.intersects(sh.transform(pawl, lambda v: flex(v, d)))

        if not hits(0.0):
            return 0.0
        lower, upper = 0.0, 1.40
        assert not hits(upper)
        for _ in range(18):
            mid = (lower + upper) / 2
            if hits(mid):
                lower = mid
            else:
                upper = mid
        return upper

    return rise


def body(part):
    vertices, faces = part
    b = fcl.BVHModel()
    b.beginModel(len(faces), len(vertices))
    b.addSubModel(vertices, faces)
    b.endModel()
    return fcl.CollisionObject(b)


def set_pose(obj, p):
    a, x, y, z = p
    c, s = cos(radians(a)), sin(radians(a))
    obj.setTransform(
        fcl.Transform(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]), np.array([x, y, z], float))
    )


def clash(p, q):
    return fcl.collide(p, q, fcl.CollisionRequest(), fcl.CollisionResult()) > 0


def trace(key, root):
    file = path(root, key)
    parts = read_mesh(file)
    count = SHELLS[key]
    assert len(parts) == count
    rotors = [(1, -18)] + ([(2, SPAN[key] + 18)] if key in SPAN else [])
    # The fixed-to-fixed snap geometry is inspected separately. Include every
    # moving-to-fixed and moving-to-moving cross-unit pair in this check.
    relay = read_mesh(path(root, "Relay"))
    bodies = list(map(body, parts + relay * len(rotors)))
    fixed = [0, *range(count, len(bodies), 2)]
    pairs = [
        (i, j) for i, j in combinations(range(len(bodies)), 2) if not (i in fixed and j in fixed)
    ]
    blocks = layers.shells(str(file))
    peak = 0.0
    if key == "K05":
        lift = flexure(blocks)
    if key == "K07":
        dog, ring = [section(p, 1.1) for p in blocks[1:]]
        for sign in [-1, 1]:
            # Check both flat stop faces for first contact, no solid overlap.
            def overlap(a):
                return ring.intersection(sh.transform(dog, lambda q: move(q, (a, 0, 0, 0)))).area

            assert overlap(sign * DOG_ANGLE) < 1e-5 and overlap(sign * (DOG_ANGLE + 0.2)) > 0.025
    lo, hi, step = window(key)
    angles = np.linspace(lo, hi, 1 + round((hi - lo) / step))
    lifts = []
    for t in angles:
        p = poses(key, t)
        if key == "K05":
            delta = lift(t)
            lifts.append(delta)
            peak = max(peak, delta)
            # Allow 0.002 mm above the contact threshold for triangle roundoff.
            v, f = parts[0]
            bodies[0] = body((flex(v, delta + 0.002 if delta else 0.0), f))
        for j, x in rotors:
            p.extend([(0.0, x, 0.0, 0.0), (11.25 - p[j][0], x, 0.0, 0.0)])
        for obj, pose in zip(bodies, p):
            set_pose(obj, pose)
        for i, j in pairs:
            if key == "K07" and (i, j) == (1, 2) and abs(t) >= DOG_ANGLE:
                continue  # Constant relative pose after either checked contact.
            assert not clash(bodies[i], bodies[j]), (key, float(t), i, j, "3D contact")
    notes = ""
    if key == "K05":
        d = np.diff(lifts)
        assert max(d) < 0.04 and min(d) < -0.45 and 0.75 < peak < 1.1
        notes = f"elastic pawl, peak estimated rise {peak:.4f} mm, no force test"
    elif key == "K07":
        notes = "both stops checked at +/-53 deg by section at Z1.1, then one turn together"
    elif key == "K09":
        notes = "two pitches incl. transfer between straight and wrapped links"
    elif key == "K10":
        notes = "upright gondolas under ideal gravity"
    return dict(
        id=key,
        from_deg=lo,
        to_deg=hi,
        step_deg=step,
        poses=len(angles),
        pairs=len(pairs),
        unexpected_contacts=0,
        relays=len(rotors),
        notes=notes,
    )
