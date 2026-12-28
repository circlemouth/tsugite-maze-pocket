"""Probe sampled obstructions. Do not infer sub-step clearance or measured torque."""

from itertools import combinations

import layers
import numpy as np
from common import g, read_mesh
from extras.law import spin
from extras.motion_check import body, clash
from kinematics import section
from shapely.geometry import Polygon

from . import ends, junction, links, logic, orbit, springs
from .generate import path
from .parts import polar, rot, shift
from .spatial import position


def checks(u, root):
    k = u.code
    objects = list(map(body, read_mesh(path(root, k))))
    out = []

    def interference(poses):
        for obj, q in zip(objects, poses, strict=True):
            position(obj, q)
        return next(
            (
                (i, j)
                for i, j in combinations(range(len(objects)), 2)
                if clash(objects[i], objects[j])
            ),
            None,
        )

    def limit(name, fn, upper, step, expected=None, quantity="deg"):
        assert not interference(fn(0.0)), (k, name)
        for a in np.arange(step, upper + 0.5 * step, step):
            pair = interference(fn(float(a)))
            if pair is not None:
                assert expected is None or pair in expected, (k, name, a, pair, expected)
                out.append(
                    dict(
                        id=k,
                        probe=name,
                        units=quantity,
                        step=step,
                        sample_last_clear=round(float(a - step), 6),
                        sample_first_contact=round(float(a), 6),
                        analytic_limit="",
                        a=pair[0],
                        b=pair[1],
                    )
                )
                return a
        raise AssertionError((k, name, "no obstruction within", upper, quantity))

    def held(label, i, j, x, y, sign, states):
        def move(t):
            q = states.copy()
            q[i] = rot(states[i][0] + sign * t, x, y)
            return q

        targets = [(1, p) for p in (4, 5, 6)] if k == "L16" and i == 1 else [(i, j)]
        return limit(label, move, 36.0, 0.125, targets)

    # The two sides of every torque path are separate. In particular
    # L10, L19 and L26 use the 16T teeth at the TOP to synchronize.
    for i, j in {
        "L03": [(1, 2)],
        "L04": [(1, 2)],
        "L05": [(1, 3), (2, 3)],
        "L08": [(1, 2)],
        "L10": [(1, 2)],
        "L15": [(1, 2)],
        "L16": [(1, 4), (2, 3)],
        "L18": [(1, 3)],
        "L19": [(1, 2)],
        "L26": [(1, 2)],
    }.get(k, []):
        for s in [-1, 1]:
            held(f"hold-{j}-spin-{i}-{s:+}", i, j, u.span if i == 2 else 0.0, 0.0, s, u.drive(0, 0))
    if k == "L25":
        for mode, sign in [(2, 1), (3, -1)]:
            for s in [-1, 1]:
                held(f"lane-{mode}-input-{s:+}", 1, 4, 0, 0, s, u.drive(0, mode))
                held(
                    f"lane-{mode}-out-{s:+}",
                    mode,
                    4,
                    u.span,
                    sign * junction.AY,
                    s,
                    u.drive(0, mode),
                )
            assert not any(interference(u.drive(a, mode)) for a in (0, 90, 180, 270))
    if k in ("L08", "L19", "L27", "L28"):
        for s in [-1, 1]:
            a = u.runs[0].start if s < 0 else u.runs[0].finish
            if k == "L19" and s > 0:
                stop = np.degrees(np.arcsin((links.LENGTH - 9) / links.BASE))
                assert stop > a + 5
                out.append(
                    dict(
                        id=k,
                        probe="straight-link singularity",
                        units="deg from +limit",
                        step="",
                        sample_last_clear="",
                        sample_first_contact="",
                        analytic_limit=round(stop - a, 5),
                        a="",
                        b="",
                    )
                )
                continue
            limit(f"beyond-{a:g}", lambda t: u.drive(a + s * t, 0), 35.0, 0.10)
    if k == "L07":
        for side in (1, 2):

            def wrong(d):
                q = u.drive(d, 2)
                q[side] = rot(90, 0 if side == 1 else u.span)
                return q

            d = limit(f"wrong-key-{side}", wrong, logic.LATCH, 0.025, [(side, 3)], "mm")
            assert d < logic.LATCH / 2
    if k == "L11":
        # Estimate angular play with crank position held. The casing is
        # an envelope, not a timing gear. Do not assign a guaranteed ratio.
        for a in range(0, 360, 15):
            for s in (-1, 1):

                def offset(delta):
                    q = u.drive(a, 0)
                    q[2] = spin(a / 3 + s * delta, (orbit.E, 0), polar(orbit.E, a) - [orbit.E, 0])
                    return q

                limit(f"apex-{a}-{s:+}", offset, 60.0, 0.5, [(0, 2)])
    if k == "L17":
        a = limit(
            "take-up",
            lambda t: [u.drive(0, 0)[0], rot(t), *u.drive(0, 0)[2:]],
            6.0,
            0.025,
            [(1, 3)],
        )
        assert springs.PICKUP < a < springs.PICKUP + 0.2
    if k == "L21":
        # Both banks arrest the wheel after the alternate hand movement.
        for i in range(2):
            q = u.drive(2 * i, 0)
            angle = held(f"pallet-{i}", 1, 2, 0, 0, 1, q)
            assert angle < 1.0
    if k == "L30":

        def maze(a, d):
            return [*u.drive(0, 0)[:1], rot(a), shift(x=d)]

        # At the starting angle a straight pull cannot skip the maze.
        limit("straight-shortcut", lambda d: maze(0, d), 2.0, 0.05, [(1, 2)], "mm")
        for i, branch in enumerate(ends.ROUTES.values()):
            a, level = branch[-1]
            sign = np.sign(a - branch[-2][0])
            assert sign
            limit(f"end-{i}", lambda t: maze(a + sign * t, level * ends.STEP), 16.0, 0.25, [(1, 2)])
    return out


def port_play(root):
    """Lock one v2 gear and find the first flank contact on both sides.

    Use the actual exported relay section one layer centre below the
    tooth top. This isolates geometric play at one mesh, not the free
    stroke of a train or the movement of an axle inside its bearing.
    """
    block = layers.shells(str(path(root, "Relay")))[1]
    points = np.asarray(section(block, 11.9).exterior.coords)
    step = 0.01
    rows = []
    for phase in np.arange(0, 22.5, 0.25):
        fixed = Polygon(g.turn(points, phase))
        # A fixed pitch axis and one full tooth pitch are sufficient:
        # all the v2 ports compared in joints() have this same section.
        for sign in (-1, 1):
            start = 11.25 - phase
            for i in range(301):
                other = Polygon(g.turn(points, start + sign * i * step) + [18.0, 0])
                if fixed.intersects(other):
                    assert i > 1
                    rows.append(
                        dict(
                            phase_deg=float(phase),
                            direction=sign,
                            last_clear_deg=round((i - 1) * step, 2),
                            first_contact_deg=round(i * step, 2),
                        )
                    )
                    break
            else:
                raise ValueError(("missing flank contact", phase, sign))
    return rows
