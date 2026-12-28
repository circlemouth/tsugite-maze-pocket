"""Pose sweeps on the final STL, including simultaneously fitted stock Relays."""

from itertools import combinations

import numpy as np
from common import read_mesh
from extras.motion_check import body, clash

from . import ends, signals, springs
from .generate import path
from .interfaces import neighbor
from .spatial import position


def warp(k, t, mode):
    """A separate deformation field for each compliant member.
    All other poses are rigid. L04 is checked in the no-load state.
    """
    if k == "L17":
        return (3, springs.spread, springs.lift(t, mode))
    if k == "L23":
        return (0, signals.bend, signals.pluck(t))
    if k == "L29":
        return (0, ends.deform, ends.deflection(t))
    return None


class Scene:
    """FCL object list in STL order. Frames have their own seat tests."""

    def __init__(self, raw, fixed):
        self.raw = raw
        self.objects = [body(part) for part in raw]
        self.pairs = [
            (i, j) for i, j in combinations(range(len(raw)), 2) if i not in fixed or j not in fixed
        ]
        self.last = {}

    def pose(self, states, flexes):
        for i, fn, value in flexes:
            if self.last.get(i) != value:
                v, f = self.raw[i]
                self.objects[i] = body((fn(v, value), f))
                self.last[i] = value
        for obj, state in zip(self.objects, states, strict=True):
            position(obj, state)

    def check(self, key, label, t):
        for i, j in self.pairs:
            assert not clash(self.objects[i], self.objects[j]), (key, label, t, i, j)


def rigged(u, root):
    parts = read_mesh(path(root, u.code))
    relay = read_mesh(path(root, "Relay"))
    n = len(parts)
    assert len(relay) == 2
    raw = parts + relay * len(u.sockets)
    return Scene(raw, {0, *range(n, len(raw), 2)})


def connect(u, states):
    result = list(states)
    for port in u.sockets:
        index = port[1]
        phi, x, y = neighbor(port)
        mesh_angle = 11.25 - u.port_phase(index) - states[index][0]
        result.extend([(phi, x, y, 0.0), (phi + mesh_angle, x, y, 0.0)])
    return result


def trace(u, root):
    rig = rigged(u, root)
    records = []
    for run in u.runs:
        grid = run.grid()
        peak = 0.0
        for t in grid:
            poses = u.drive(t, run.mode)
            extra = warp(u.code, t, run.mode)
            if extra:
                peak = max(peak, float(np.max(extra[2])))
            rig.pose(connect(u, poses), [extra] if extra else [])
            rig.check(u.code, run.label, float(t))
        records.append(
            dict(
                id=u.code,
                mode=run.label,
                parameter=parameter(u.code, run),
                start=run.start,
                finish=run.finish,
                step=round(float(grid[1] - grid[0]), 9),
                poses=len(grid),
                pairs=len(rig.pairs),
                relay_count=len(u.sockets),
                peak_model_flex_mm=round(peak, 6),
                intersections=0,
            )
        )
    return records


def parameter(k, run):
    if run.label.endswith("-mm"):
        return "mm"
    if k == "L21" and run.label == "alternating":
        return "half-step"
    if k == "L30":
        return "path segment"
    return "degree"
