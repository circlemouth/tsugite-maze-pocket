"""Probe the first obstruction beyond the recommended reciprocating range."""

from itertools import combinations
from common import read_mesh
from extras.motion_check import set_pose, body, clash, window
from registry import path
from extras.law import poses


def stops(key, root):
    if key not in ("K01", "K02", "K04"):
        return []
    parts = list(map(body, read_mesh(path(root, key))))

    def obstruction(t):
        for o, p in zip(parts, poses(key, t)):
            set_pose(o, p)
        return next(
            ((i, j) for i, j in combinations(range(len(parts)), 2) if clash(parts[i], parts[j])),
            None,
        )

    lo, hi, _ = window(key)
    rows = []
    for start, sign in [(lo, -1), (hi, 1)]:
        assert obstruction(start) is None
        for i in range(1, 201):
            angle = start + sign * i * 0.5
            collision = obstruction(angle)
            if collision is None:
                continue
            # Refine inside the final half-degree interval.
            for j in range(1, 11):
                a = angle - sign * 0.5 + sign * 0.05 * j
                hit = obstruction(a)
                if hit is not None:
                    rows.append(
                        dict(
                            id=key,
                            end_deg=start,
                            obstruction_deg=round(a, 2),
                            shell_a=hit[0],
                            shell_b=hit[1],
                        )
                    )
                    break
            break
    assert len(rows) == 2, (key, rows)
    return rows
