"""Check straight insertion, one unit at a time, on the exported triangle meshes."""

from math import ceil

import numpy as np
from common import RULES, read_mesh
from extras.motion_check import clash

from .motion import Scene
from .spatial import position, transform
from .trains import DEMOS, arrange, file_for, mesh_pairs, phase_error, states

SAMPLES_PER_MM = 20


def assembly_order(key):
    # Centre limited strokes, including L29, rather than fitting them at a stop.
    run = DEMOS[key][1]
    assert run.start <= 0 <= run.finish
    nodes = arrange(key, 0.0)
    if key == "TwoPlanes":
        # The lower L24 ring obstructs the straight approach of the upper L14.
        # Fit the upper branch before extending the lower one.
        assert [n.code for n in nodes[3:]] == ["Relay", "L10", "Relay", "L24", "Relay", "L14"]
        nodes = nodes[:3] + nodes[7:] + nodes[3:7]
    return nodes


def insertion(key, root):
    nodes = assembly_order(key)
    edges = mesh_pairs(nodes)
    assert phase_error(edges, nodes) < 1e-7
    raw, groups = [], []
    for node in nodes:
        parts = read_mesh(file_for(root, node.code))
        assert len(parts) == len(node.states)
        groups.append(range(len(raw), len(raw) + len(parts)))
        raw.extend(parts)
    scene = Scene(raw, {g.start for g in groups})
    poses, fields = states(nodes)
    scene.pose(poses, fields)
    # Use the same flexed vertices for the broad phase and the triangle tests.
    shapes = [v for v, _ in raw]
    for i, fn, value in fields:
        shapes[i] = fn(shapes[i], value)
    xyz = [transform(v, q) for v, q in zip(shapes, poses, strict=True)]
    low = np.array([v.min(axis=0) for v in xyz]) - 1e-6
    high = np.array([v.max(axis=0) for v in xyz]) + 1e-6
    fork = RULES["coupling"]["protrusion"]
    rows = []
    for j, group in enumerate(groups[1:], 1):
        # Each new unit approaches from +X and connects to exactly one earlier
        # frame. Even a right-hand control with heading 180 slides to the left.
        mates = [sorted((a, b)) for a, b in edges if max(a[0], b[0]) == j]
        assert len(mates) == 1, (key, j, mates)
        (i, a, _), (_, b, _) = mates[0]
        assert nodes[i].x < nodes[j].x
        offset = group.start
        start = ceil(np.max(high[:offset, 0]) - np.min(low[group, 0])) + 1
        assert start > fork
        # Earlier solids are fixed in place. Y and Z are invariant. The new
        # solid's leftmost X occurs at gap zero, its final seated position.
        candidates = [
            (s, t, low[s, 0] - high[t, 0], high[s, 0] - low[t, 0])
            for t in group
            for s in range(offset)
            if np.all(low[s, 1:] <= high[t, 1:]) and np.all(low[t] <= high[s])
        ]
        count = 0
        n = SAMPLES_PER_MM * start
        for step in range(n, -1, -1):
            gap = step / SAMPLES_PER_MM
            for t in group:
                q = poses[t]
                position(scene.objects[t], (q[0], q[1] + gap, *q[2:]))
            for s, t, lo, hi in candidates:
                if not lo <= gap <= hi:
                    continue
                if (s, t) == (groups[i].start, offset) and gap <= fork:
                    # The mating frames have an intentional snap fit. The
                    # separate seat and latch checks handle this pair only.
                    continue
                count += 1
                assert not clash(scene.objects[s], scene.objects[t]), (key, j, s, t, gap)
        # At gap 0 the new unit is seated for all subsequent insertions.
        rows.append(
            dict(
                name=key,
                step=j,
                seat_index=i + 1,
                seat=nodes[i].code,
                new_index=j + 1,
                added=nodes[j].code,
                heading_deg=nodes[j].heading,
                seat_shaft=a,
                added_shaft=b,
                seat_angle_deg=round(nodes[i].states[a][0], 6),
                added_angle_deg=round(nodes[j].states[b][0], 6),
                start_gap_mm=start,
                step_mm=1 / SAMPLES_PER_MM,
                poses=n + 1,
                triangle_tests=count,
                intersections_outside_snap=0,
            )
        )
    return rows
