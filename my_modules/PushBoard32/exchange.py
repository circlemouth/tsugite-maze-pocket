"""End stations of a single reusable drive. Front view A2..G5.

A single, fixed five-part run leaves one socket on its right and one below.
For each candidate use the paired reference follower at the opposite station.
Verify the selected end can come off with the opposite end still in place.
"""

from dataclasses import replace
from pathlib import Path
import csv
import argparse
import numpy as np
from board_examples import unit, start
from arrangements import relays, unique_holes
from verify_motion import Bench
from engagement import graph
from release import dependencies

OPTIONS = (
    "Slide Rock Straight Left Right Split Half Double TwoFifths FiveHalves "
    "Ratio17 Ratio30 Pulse TwinPulse Geneva Orbit K03 K06 K08 K09 E08 F06 G06 "
    "H01 I03 L02 L03 L04 L05 L09 L10 L11 L12 L13 L14 L15 L18 L23 L24 L26"
).split()


def pair(right, lower, t=0.0):
    junction = unit("H01", t, 2, 1)
    a = junction[1][2][0]
    lead = start(t)
    drive = [(replace(p, y=1), q, f) for p, q, f in lead]
    drive.extend([junction, relays("RA", a, 4, 1), relays("Relay", t, 2, 2, 90)])
    return drive + [unit(right, a, 5, 1), unit(lower, t, 2, 3, 90)]


def check(root, k, side, n=1441):
    assert side in {"F2", "C4"} and k in OPTIONS and n > 1
    names = (k, "L10") if side == "F2" else ("K08", k)
    rows = pair(*names)
    stops = dependencies(root, rows)
    chosen = 5 if side == "F2" else 6
    # A blockage of the other end is not a failure of the chosen end.
    assert not any(i == chosen for i, j in stops), ("blocked", side, stops)
    holes = unique_holes([p for p, q, field in rows])
    assert min(x for x, y in holes) >= 0 and min(y for x, y in holes) >= 0
    assert max(y for x, y in holes) <= 4 and max(x for x, y in holes) <= 6
    graph(rows)
    frame = Bench(root, rows)
    box = [np.full(2, np.inf), np.full(2, -np.inf)]
    for t in np.linspace(0.0, 360.0, n):
        rows = pair(*names, t)
        clash = frame.collisions(rows)
        assert not clash, (t, clash)
        graph(rows)
        for ident, (r, d) in frame.transforms.items():
            if ident[0] != chosen:
                continue
            a, b = frame.bounds[ident]
            c = (r @ ((b + a) / 2) + d)[:2]
            radius = (abs(r) @ ((b - a) / 2))[:2]
            box[0] = np.minimum(box[0], c - radius)
            box[1] = np.maximum(box[1], c + radius)
    return [
        side,
        k,
        "Grid75" if max(x for x, y in holes) > 5 else "Grid65",
        n,
        *[round(float(v), 3) for v in np.concatenate(box)],
    ]


def report(root, options, count):
    out = []
    for key in options:
        for side in ("F2", "C4"):
            result = check(root, key, side, count)
            out.append(result)
            print(*result, flush=True)
    if not options == OPTIONS or count != 1441:
        return
    assert len(set(OPTIONS)) == len(OPTIONS) == 40
    right = [a for a in out if a[0] == "F2"]
    lower = [a for a in out if a[0] == "C4"]
    assert sum(a[2] == "Grid65" for a in right) == 15
    assert all(a[2] == "Grid65" for a in lower)
    assert min(a[4] for a in right) - max(a[6] for a in lower) > 18.0
    with (root / "stations.csv").open("w", encoding="utf-8-sig", newline="") as fd:
        writer = csv.writer(fd, lineterminator="\n")
        writer.writerow("socket option board poses min_x min_y max_x max_y".split())
        writer.writerows(out)


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Do not disable assertions")
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("ids", nargs="*")
    cli.add_argument("--poses", type=int, default=1441)
    args = cli.parse_intermixed_args()
    report(args.folder, args.ids or OPTIONS, args.poses)
