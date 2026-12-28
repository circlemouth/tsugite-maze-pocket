"""Full trains assembled in v2 coordinates. Every adjacent mesh reverses sign."""

from collections import Counter
from dataclasses import dataclass
from itertools import combinations
from math import floor, remainder

import layers
import numpy as np
from common import RULES, g, read_mesh
from extras.law import poses as original
from extras.law import spin
from joints import place
from kinematics import section
from registry import path as previous
from scipy.optimize import minimize_scalar

from . import differential, drive, junction, signals, springs
from .generate import BATCHES, FEATURE, lookup, path
from .interfaces import frame_overlap
from .motion import Scene, parameter, warp
from .parts import Run, primary, rot, shift


@dataclass
class Node:
    code: str
    x: float
    y: float
    states: list
    heading: int = 0
    field: tuple | None = None

    def world(self):
        for q in self.states:
            p = g.turn(np.array(q[1:3], float), self.heading) + [self.x, self.y]
            assert self.heading == 0 or len(q) == 4
            yield (self.heading + q[0], *p, *q[3:])


def unit(code, x, t, mode=0, y=0):
    if code in ("Start", "Relay"):
        return Node(code, x, y, primary(t))
    if code.startswith("K"):
        return Node(code, x, y, original(code, t))
    return Node(code, x, y, lookup[code].drive(t, mode), field=warp(code, t, mode))


def inlet(a, key="Start"):
    return [unit(key, -36, a), unit("Relay", -18, 11.25 - a)]


def append(nodes, next_code, port=1):
    current = nodes[-1]
    u = lookup[current.code]
    output = next(p for p in u.sockets if p[1] == port and not p[0])
    x = current.x + output[2]
    y = current.y + output[3]
    a = current.states[port][0] + u.port_phase(port)
    nodes.extend([unit("Relay", x + 18, 11.25 - a, y=y), unit(next_code, x + 36, a, y=y)])


def direct(nodes, next_code):
    # These outputs are half a tooth ahead. Drive a centred follower
    # directly so that small strokes cross only one external mesh.
    n = nodes[-1]
    u = lookup[n.code]
    port = 1 if u.route == "start" else 2
    assert u.port_phase(port) == 11.25
    t = -n.states[port][0]
    target = lookup[next_code].runs[0]
    assert target.start <= t <= target.finish
    nodes.append(unit(next_code, n.x + u.span + 18, t, y=n.y))


def row(t, *codes):
    nodes = inlet(t) + [unit(codes[0], 0, t)]
    for code in codes[1:]:
        if nodes[-1].code == "L01":
            direct(nodes, code)
        else:
            append(nodes, code, 2 if lookup[nodes[-1].code].route == "forward" else 1)
    return nodes


def pair(k, t, mode):
    middle = unit(k, 0, t, mode)
    a, b = middle.states[1][0], middle.states[2][0]
    x = lookup[k].span
    return inlet(a) + [
        middle,
        Node("Relay", x + 18, 0, primary(11.25 - b), 180),
        Node("Start", x + 36, 0, primary(b), 180),
    ]


MAXIMUM = minimize_scalar(lambda t: -drive.wiper(t)[2][0], bounds=(180, 240), method="bounded")


def clutch(t, follower="L28"):
    # Begin after one engaged turn. Withdraw, take one free turn at
    # the input, and re-engage. The output can roll both ways around 360.
    y = drive.OFF * min(t, 1, 3 - t)
    relief = drive.select(y, 1)[1][0]
    a = 360 + 360 * min(1.0, max(0.0, t - 1.0)) + relief
    b = 360 - relief
    idle = spin(-504, (drive.MID, drive.Y), (0, y))
    q = primary(a) + [rot(b, drive.D), idle, shift(y=y)]
    nodes = inlet(a) + [Node("L05", 0, 0, q)]
    append(nodes, follower, 2)
    return nodes


def rectifier(t, reeds=False):
    # Hold the overrunning ring through each return stroke. At the
    # next engagement it can be two pitches ahead of the input.
    turn = floor(t / 360)
    theta = t - 360 * turn
    nodes = row(theta, "L18")
    a = nodes[-1].states[2][0]
    advance = 2 * springs.PITCH
    previous = -MAXIMUM.fun - springs.PICKUP + (turn - 1) * advance if turn else 0.0
    ring = max(
        previous, (a if theta <= MAXIMUM.x else -MAXIMUM.fun) - springs.PICKUP + turn * advance
    )
    rel = a - ring + turn * advance
    v = springs.lift(rel, 1) if theta > MAXIMUM.x or ring == previous else 0.0
    q = primary(a) + [rot(-ring * 26 / 14, drive.D), rot(ring)]
    nodes.append(unit("Relay", drive.D + 18, 11.25 - a))
    nodes.append(Node("L17", drive.D + 36, 0, q, field=(3, springs.spread, v)))
    if reeds:
        append(nodes, "L23", 2)
    return nodes


def gravity(t):
    # Each crossing has a full stroke at horizontal, between two half turns.
    modes = [
        (signals.SLIP * (2 * t - 1), 2),
        ((t - 1) * 180, 1),
        (signals.SLIP * (5 - 2 * t), 3),
        ((t - 2) * 180, 0),
    ]
    value, mode = modes[min(int(t), 3)]
    block = unit("L22", 0, value, mode)
    nodes = inlet(block.states[1][0]) + [block]
    append(nodes, "L12")
    return nodes


def fork_draw(t, planes=False):
    # Neutral, lower, turn, cross over, upper, turn.
    TRAVEL = junction.TRAVEL
    commands = [(TRAVEL * t, 1), (360 * (t - 1), 2), (TRAVEL * (5 - 2 * t), 1), (360 * (t - 3), 3)]
    value, mode = commands[min(3, int(t))]
    switch = unit("L25", 0, value, mode)
    if t >= 2:
        a = switch.states[1][0]
        switch.states[1] = rot(a + 360)
        q = switch.states[4]
        switch.states[4] = spin(q[0] - 432.0, (junction.ID, 0), (0, switch.states[5][2]))
    lower = [switch]
    upper = [switch]
    append(lower, "L10", 2)
    if planes:
        append(lower, "L24", 2)
        append(upper, "L14", 3)
    else:
        # Reverse the quick-return stroke through a second idler
        # upstream of the lever. No idler in the oscillating section.
        append(upper, "Relay", 3)
        relay = upper[-1]
        upper.append(unit("L01", relay.x + 18, 11.25 - relay.states[1][0], y=relay.y))
        direct(upper, "L27")
    return inlet(switch.states[1][0]) + [switch] + lower[1:] + upper[1:]


def geared_pair(t):
    # Both knobs advance together. Left input = -2t/3, right = t.
    # The differential turns the planet centres through -5t/9.
    left = row(t, "L03", "L16")
    middle = left[-1]
    middle.states = differential.relative(middle.states[1][0], t)
    right = pair("L16", t, 0)[-2:]
    for node in right:
        node.x += middle.x
    return left + right


def accumulator(t):
    # Reverse the L17 output again so the spiral progresses forward.
    # The second port of L26 starts half a port tooth out of phase.
    nodes = rectifier(t)
    append(nodes, "L26", 2)
    append(nodes, "L28", 2)
    assert 0 <= nodes[-1].states[1][0] <= 493
    return nodes


# id: kit, input parameter, program. Trials named Earlier also need
# one of the previously published parts from ../plates.
DEMOS = {
    "ShortGrip": ("Bench9", Run(), ("L01", "L08")),
    "WideGrip": ("Bench9", Run(), ("L02", "L08")),
    "Lift": ("Bench9", Run(), ("L02", "L19")),
    "Draw": ("Bench9", Run(), ("L01", "L27")),
    "Paddle": ("Bench9", lookup["L29"].runs[0], ("paddle",)),
    "Phase": ("Match9", Run(), ("twin", "L06", 3)),
    "Unlock": ("Match9", Run("align-and-push", 0, 4, 1 / 360), ("unlock",)),
    "Balance": ("Match9", Run(), ("twin", "L16", 0)),
    "Subtract": ("Match9", Run(), ("twin", "L16", 3)),
    "Higher": ("Match9", Run(), ("twin", "L20", 1)),
    "Release": ("Match9", lookup["L21"].runs[2], ("twin", "L21", 0)),
    "LaneA": ("Route9", Run(), ("fork", 2)),
    "LaneB": ("Route9", Run(), ("fork", 3)),
    "Neutral": ("Route9", Run(), ("fork", 0)),
    "Select": ("Route9", lookup["L25"].runs[1], ("fork", 1)),
    "Blower": ("Route9", Run(), ("L04", "L26")),
    "Wind": ("Gate6", lookup["L28"].runs[0], ("L05", "L28")),
    "Finish": ("Gate6", lookup["L30"].runs[0], ("maze",)),
    "Overrun": ("Pulse6", Run(), ("rectifier",)),
    "Chime": ("Pulse6", Run(), ("L17", "L23")),
    "Spatial": ("Space9", Run(), ("L09", "L12", "L24")),
    "Vane": ("Space9", Run(), ("L13", "L09")),
    "Weight": ("Space9", Run("gravity", 0, 4, 1 / 360), ("gravity",)),
    "Roll": ("Loops6", Run(), ("L15", "L14")),
    "Chamber": ("Loops6", Run(), ("L11", "L14")),
    "FreeSpin": ("Gate6", Run("clutch", 0, 3, 1 / 360), ("clutch",)),
    "PauseDraw": ("Bench9", Run("pause", 0, 4, 1 / 360), ("pause",)),
    "Beats": ("Pulse6", Run(finish=1440), ("beats",)),
    "ForkDraw": ("Fork9", Run("branch", 0, 4, 1 / 480), ("branch",)),
    "EarlierRacks": ("Bench9", Run(), ("L02", "K01")),
    "EarlierRod": ("Route9", Run(finish=1080), ("L03", "K08")),
    "ThumbLift": ("Bench9", lookup["L29"].runs[0], ("paddle", "L19")),
    "GearedPair": ("Match9", Run(), ("geared-pair",)),
    "Stride": ("Route9", Run(finish=1080, increment=0.25), ("L23", "L03", "L10")),
    "ReverseMaze": ("Gate6", lookup["L30"].runs[0], ("maze", "L03")),
    "Accumulator": ("Pulse6", Run(finish=1800), ("meter",)),
    "TwoPlanes": ("Route9", Run("branch", 0, 4, 1 / 480), ("branch", "planes")),
}


# Parts borrowed from another kit, or a single Relay printed separately.
EXTRA = {
    "EarlierRacks": ("K01",),
    "EarlierRod": ("K08",),
    "PauseDraw": ("L05",),
    "Beats": ("Relay",),
    "GearedPair": ("L03", "Relay"),
    "Stride": ("L23",),
    "ReverseMaze": ("L03",),
    "Accumulator": ("Relay", "Relay", "L26", "L28"),
    "TwoPlanes": ("Relay", "L14", "L24"),
}


def arrange(key, t):
    _, run, codes = DEMOS[key]
    if codes[0] == "unlock":
        # Align the left key, then the right. Release before either turns again.
        if t < 1:
            return pair("L07", 180 * (1 - t), 0)
        if t < 2:
            return pair("L07", 90 * (2 - t), 1)
        return pair("L07", lookup["L07"].runs[2].finish * min(t - 2, 4 - t), 2)
    if codes[0] == "gravity":
        return gravity(t)
    if codes[0] == "pause":
        nodes = row(t * 360, "L05", "L01") if t < 1 else clutch(t - 1, "L01")
        direct(nodes, "L27")
        return nodes
    if codes[0] == "beats":
        return rectifier(t, True)
    if codes[0] == "clutch":
        return clutch(t)
    if codes[0] == "branch":
        return fork_draw(t, planes=codes[-1] == "planes")
    if codes[0] == "geared-pair":
        return geared_pair(t)
    if codes[0] == "meter":
        return accumulator(t)
    if codes[0] == "twin":
        return pair(codes[1], t, codes[2])
    if codes[0] == "paddle":
        nodes = [unit("L29", 0, t)]
        direct(nodes, "L08")
        if len(codes) == 2:
            direct(nodes, codes[1])
        return nodes
    if codes[0] == "rectifier":
        return rectifier(t)
    if codes[0] == "fork":
        switch = unit("L25", 0, t, codes[1])
        nodes = inlet(switch.states[1][0]) + [switch]
        # Two branches, on the correct sides of the plate. During a
        # change of lane the two outputs must be allowed to move.
        positive = [switch]
        append(positive, "L10", 2)
        negative = [switch]
        append(negative, "L03", 3)
        return nodes + positive[1:] + negative[1:]
    if codes[0] == "maze":
        end = unit("L30", 0, t)
        a = end.states[1][0]
        # Invert the signed ratio to obtain the handle angle.
        nodes = row(-1.5 * a, "L03") if codes[-1] == "L03" else row(a, "L05")
        end.x = drive.D + 36
        return nodes + [unit("Relay", drive.D + 18, 11.25 - a), end]
    return row(t, *codes)


def states(nodes):
    positions = []
    fields = []
    for node in nodes:
        if node.field:
            i, fn, value = node.field
            fields.append((i + len(positions), fn, value))
        positions.extend(node.world())
    return positions, fields


def file_for(root, key):
    return previous(root / ".cache" / "earlier", key) if key.startswith("K") else path(root, key)


def mesh_pairs(nodes):
    """Mate each socket once at an actual v2 port. A trailing fork may be unused."""
    assert RULES["gear"]["teeth"] == 16 and RULES["gear"]["center_distance"] == 18
    plugs, sockets = {}, {}
    for i, n in enumerate(nodes):
        assert n.heading in (0, 180)
        sign = 1 if n.heading == 0 else -1
        if n.code in lookup:
            ports = lookup[n.code].sockets
        else:
            assert n.code in ("K01", "K08", "Start", "Relay")
            ports = []
            if n.code != "Start":
                ports.append((True, 1, 0.0, 0.0, 180))
            if n.code in ("Start", "Relay"):
                ports.append((False, 1, 0.0, 0.0, 0))
        for socket, shaft, x, y, angle in ports:
            direction = sign * (1 if angle == 0 else -1)
            axis = n.x + sign * x
            face = axis + direction * RULES["coordinates"]["joint_axis_to_face"]
            key = (round(face, 7), round(n.y + sign * y, 7), -direction if socket else direction)
            group = sockets if socket else plugs
            assert key not in group
            offset = lookup[n.code].port_phase(shaft) if n.code in lookup else 0.0
            group[key] = (i, shaft, n.heading + offset)
    assert sockets.keys() <= plugs.keys(), (sockets, plugs)
    pairs = [(plugs[key], s) for key, s in sockets.items()]
    assert len(pairs) == len(nodes) - 1
    reached = {0}
    while len(reached) < len(nodes):
        count = len(reached)
        for (i, _, _), (j, _, _) in pairs:
            if i in reached or j in reached:
                reached.update((i, j))
        assert len(reached) > count, "disconnected assembly"
    return pairs


def phase_error(pairs, nodes):
    """A crest must face a valley at every interface, including reversed controls."""
    pitch = 360.0 / RULES["gear"]["teeth"]
    return max(
        abs((nodes[i].states[a][0] + p + nodes[j].states[b][0] + q) % pitch - pitch / 2)
        for (i, a, p), (j, b, q) in pairs
    )


def mesh_step(pairs, previous, current):
    """Adjacent shafts must turn by equal and opposite signed increments.

    Each step is shorter than half a tooth. Unwrap at a full revolution,
    not at a tooth pitch, so a sudden one-tooth skip cannot pass as zero.
    A stationary pair (e.g. on an idle branch) is permitted.
    """
    peak = mismatch = 0.0
    for pair in pairs:
        a, b = (
            remainder(current[i].states[k][0] - previous[i].states[k][0], 360.0) for i, k, _ in pair
        )
        assert max(abs(a), abs(b)) < 180.0 / RULES["gear"]["teeth"], (pair, a, b)
        assert abs(a + b) < 1e-7, (pair, a, b)
        peak = max(peak, abs(a), abs(b))
        mismatch = max(mismatch, abs(a + b))
    return peak, mismatch


def assembly(key, root):
    kit, run, codes = DEMOS[key]
    nodes = arrange(key, run.start)
    used = [n.code for n in nodes]
    if kit in FEATURE:
        assert tuple(used) == FEATURE[kit], (key, used)
    added = Counter(used) - Counter(BATCHES[kit])
    assert added == Counter(EXTRA.get(key, ())), (key, added)
    raw = []
    fixed = set()
    frames = []
    solids = []
    for node in nodes:
        f = file_for(root, node.code)
        p = read_mesh(f)
        assert len(p) == len(node.states)
        solids.append((p[0], node.heading, node.x, node.y))
        fixed.add(len(raw))
        raw.extend(p)
        frames.append(place(layers.shells(str(f))[0], node.heading, node.x, node.y))
    # Include non-neighbouring and cross-branch pairs, not just mates.
    peak = 0.0
    for z in np.arange(0.1, 23.61, 0.2):
        profiles = [section(block, z) for block in frames]
        for a, b in combinations(profiles, 2):
            peak = max(peak, a.intersection(b).area)
    assert peak < 0.0001, (key, "frame", peak)
    overlap = frame_overlap(solids)
    rig = Scene(raw, fixed)
    grid = run.grid()
    layout = [(n.code, n.x, n.y, n.heading) for n in nodes]
    pairs = mesh_pairs(nodes)
    error = peak_step = peak_mismatch = 0.0
    previous_pose = nodes
    for t in grid:
        pose = arrange(key, t)
        assert layout == [(n.code, n.x, n.y, n.heading) for n in pose]
        error = max(error, phase_error(pairs, pose))
        assert error < 1e-7, (key, t, error)
        step, mismatch = mesh_step(pairs, previous_pose, pose)
        peak_step = max(peak_step, step)
        peak_mismatch = max(peak_mismatch, mismatch)
        previous_pose = pose
        positions, fields = states(pose)
        assert len(positions) == len(raw)
        rig.pose(positions, fields)
        rig.check(key, run.label, float(t))
    return dict(
        name=key,
        kit=kit,
        extra=" ".join(added.elements()),
        units=" ".join(used),
        parameter="path segment"
        if codes[0] in ("clutch", "branch", "gravity", "unlock", "pause")
        else parameter(
            codes[1]
            if codes[0] == "twin"
            else "L30"
            if codes[0] == "maze"
            else "L25"
            if codes[0] == "fork"
            else "",
            run,
        ),
        start=run.start,
        finish=run.finish,
        poses=len(grid),
        pairs=len(rig.pairs),
        solids=len(raw),
        connections=len(pairs),
        max_phase_error_deg=error,
        max_mesh_step_deg=peak_step,
        max_reversal_error_deg=peak_mismatch,
        sampled_frame_mm2=round(peak, 8),
        **overlap,
        intersections=0,
    )
