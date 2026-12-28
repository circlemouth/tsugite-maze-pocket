"""Verify the two Try6 drive trains and measure the five shared families."""

from itertools import combinations

import numpy as np

from common import read_mesh
from registry import BATCHES, path
from extras.law import IDLE, SPAN, poses
from extras.motion_check import body, clash, set_pose
from variants import VARIANTS, poses as variant_pose
from layout import phase


def arrangement(middle, t):
    """Port centres in the print coordinates. Each external mesh reverses drive."""
    drive = poses(middle, t)
    angle = drive[2][0]
    d = SPAN[middle]
    return [
        ("Start", -36, [IDLE, (t, 0, 0, 0)]),
        ("Relay", -18, [IDLE, (11.25 - t, 0, 0, 0)]),
        (middle, 0, drive),
        ("Relay", d + 18, [IDLE, (11.25 - angle, 0, 0, 0)]),
        ("K08", d + 36, poses("K08", angle)),
    ]


def train_states(middle, t):
    return [(a, x + dx, dy, dz) for _, x, node in arrangement(middle, t) for a, dx, dy, dz in node]


def train_range(middle):
    # One turn returns an ellipse to its start. The chain needs two turns.
    return {"K03": 360, "K09": 720}[middle]


def trial(middle, root):
    layout = arrangement(middle, 0)
    group = [k for k, _, _ in layout]
    assert sorted(group + ["K03" if middle == "K09" else "K09"]) == sorted(BATCHES["Try6"])
    objects, fixed = [], set()
    for k, _, states in layout:
        fixed.add(len(objects))
        model = read_mesh(path(root, k))
        assert len(model) == len(states)
        objects.extend(map(body, model))
    pairs = [
        (i, j) for i, j in combinations(range(len(objects)), 2) if i not in fixed or j not in fixed
    ]
    stop = train_range(middle)
    ticks = np.linspace(0, stop, 2 * stop + 1)
    for t in ticks:
        states = train_states(middle, t)
        for obj, state in zip(objects, states, strict=True):
            set_pose(obj, state)
        for i, j in pairs:
            assert not clash(objects[i], objects[j]), (middle, t, i, j)
    return dict(
        middle=middle,
        units=len(group),
        layout=" > ".join(group),
        moving_pairs=len(pairs),
        poses=len(ticks),
        step_deg=0.5,
        sampled_contacts=0,
    )


def comparisons():
    """Matched ideal input intervals. Start after a tooth sector for Pulse types."""
    rows = []
    for t in range(361):

        def output(k, angle):
            return variant_pose(VARIANTS[k], angle)[2]

        rows.append(
            dict(
                input_deg=t,
                Pulse_deg=phase("Pulse", 9)[1] - phase("Pulse", t + 9)[1],
                TwinPulse_deg=phase("TwinPulse", 9)[1] - phase("TwinPulse", t + 9)[1],
                E08_deg=output("E08", 9)[0] - output("E08", t + 9)[0],
                Slide_mm=-phase("Slide", t)[1],
                F06_mm=-output("F06", t)[2],
                Rock_deg=phase("Rock", t)[1],
                G06_deg=output("G06", t)[0],
                Split_both_deg=phase("Split", t)[1],
                H01_branch_deg=variant_pose(VARIANTS["H01"], t)[1][0],
                H01_straight_deg=output("H01", t)[0],
                Geneva_deg=-phase("Geneva", t)[1],
                I03_deg=-output("I03", t)[0],
            )
        )
    result = {k: np.array([r[k] for r in rows]) for k in rows[0]}

    def advances(k):
        v = result[k + "_deg"]
        active = np.diff(v) > 1e-8
        ends = np.flatnonzero(np.diff(np.r_[False, active, False])).reshape(-1, 2)
        return [(int(a), round(v[b] - v[a], 5)) for a, b in ends]

    assert advances("Pulse") == [(180, 180)]
    assert advances("TwinPulse") == [(90, 90), (270, 90)]
    assert advances("E08") == [(90, 108), (288, 72)]
    assert advances("Geneva") == [(135, 90)]
    assert advances("I03") == [(90, 90), (225, 90)]
    for label, n in (("Slide_mm", 1), ("F06_mm", 3), ("Rock_deg", 1), ("G06_deg", 3)):
        v = result[label][:-1]
        assert sum((v > np.roll(v, 1)) & (v > np.roll(v, -1))) == n, label
    assert np.allclose(result["Split_both_deg"], -result["input_deg"])
    assert np.allclose(result["H01_branch_deg"], result["input_deg"])
    assert np.allclose(result["H01_straight_deg"], -0.56 * result["input_deg"])
    return [{k: round(float(v), 6) for k, v in r.items()} for r in rows]
