"""Build single-material geometry and verify installed configurations.
All coordinates in the CSV refer to the FRONT view (X right, Y down).
"""

import argparse
import csv
from pathlib import Path
from hashlib import sha256
import numpy as np

from inventory import ALL
from board_examples import EXTRA, DEMOS, case, starter, center, placements
from batches import KITS, pack
from hardware import BODY, produce
from marks import caption
from tiles import TILES, make_tiles
from display import PARK, check as parking, joins, strap_clearance
from release import describe
from engagement import graph
from tooth_contact import contacts
from geometry_checks import check_seating, shape, links
from verify_motion import Bench, trials
from arrangements import unique_holes
from socket_checks import witnesses, required_flex


def table(folder, name, head, rows):
    with (folder / name).open("w", encoding="utf-8-sig", newline="") as fd:
        writer = csv.writer(fd, lineterminator="\n")
        writer.writerow(head)
        writer.writerows(rows)


def addr(x, y):
    return chr(65 + int(x)) + str(int(y) + 1)


def coordinate(p):
    return addr(p.x, p.y), p.heading % 360, " ".join(addr(*v) for v in list(p.holes())[1:])


def build(root):
    root.mkdir(exist_ok=False, parents=True)
    for k in BODY:
        produce(root, k)
    make_tiles(root)
    for k, items in KITS.items():
        pack(root, k, items)
    print(len(BODY), len(TILES) + 1, len(KITS), "models / boards and strap / trays")


def units(root):
    assert len(list(placements())) == 43
    rec = []
    for k in [*BODY, *TILES, "Join"]:
        count = shape(root, k)
        key = check_seating(root, k) if k in BODY or k == "Join" else (0, "")
        file = root / "3MF" / (k + ".3mf")
        rec.append([k, count, *key, sha256(file.read_bytes()).hexdigest()])
    table(root, "geometry.csv", ["model", "shells", "keys", "back_clearance_mm", "3mf_sha256"], rec)
    flex = required_flex()
    table(
        root,
        "latch.csv",
        ["shift_x", "shift_y", "pull_mm", "x+", "y+", "x-", "y-"],
        witnesses(root),
    )
    table(
        root,
        "spring.csv",
        ["travel_mm", "minus_0.2_mm", "center_mm", "plus_0.2_mm"],
        [[round(i * 0.02, 2), *np.round(v, 5)] for i, v in enumerate(flex)],
    )
    table(
        root, "teeth.csv", ["id", "min_gap_mm", "max_gap_mm"], [[k, *v] for k, v in links().items()]
    )
    low, a, b = parking(root)[0]
    table(root, "straps.csv", ["end_a", "end_b"], [[addr(*a), addr(*b)] for a, b in joins()])
    assert low > 4.0, (low, a, b)
    table(
        root,
        "parking.csv",
        ["model", "key", "clockwise_deg", "guides"],
        [[p.code, *coordinate(p)] for p in PARK],
    )
    print("Minimum parked AABB separation along at least one axis", low, a, b)


def layout(root, k, blocking, mesh, zero):
    rows = starter(k) if k in ALL else case(k)
    rows, dim = center(rows)
    result = describe(k, rows, root)
    assert not result["cycle"], result
    rig = Bench(root, rows)
    conflicts = rig.collisions(rows)
    assert not conflicts, (k, conflicts)
    for a, b in contacts(rig, rows):
        first, second = (coordinate(rows[ref[0]][0])[0] for ref in [a, b])
        mesh.append([k, first, a[2], a[1], second, b[2], b[1], -6.0, 6.0])
    tile = "2 Grid65 + 2 Join" if dim[0] == 12 else f"Grid{dim[0]}{dim[1]}"
    if dim[0] == 12:
        occupied = unique_holes([p for p, _, _ in rows])
        strap_clearance(root, [p for p, _, _ in rows], [((5, y), (6, y)) for y in (0, 4)])
        assert not occupied.keys() & {(5, 0), (6, 0), (5, 4), (6, 4)}
    for j, i in enumerate(result["order"], 1):
        p = rows[i][0]
        code = coordinate(p)[0]
        need = [coordinate(rows[b][0])[0] for a, b, _ in result["edges"] if a == i]
        blocking.append([k, code, caption(p.code), " ".join(need)])
        zero.append([k, code, caption(p.code), round(rows[i][1][1][0], 5)])
        yield [k, tile, j, p.code, caption(p.code), *coordinate(p)]


def layouts(root):
    all_rows, blocking, mesh, zero = [], [], [], []
    for k in (*ALL, *DEMOS, *EXTRA):
        all_rows.extend(layout(root, k, blocking, mesh, zero))
    table(
        root, "release.csv", ["test", "remove_key", "mark", "first_remove_neighbours_at"], blocking
    )
    table(
        root,
        "pairs.csv",
        [
            "test",
            "key_a",
            "a",
            "shell_a",
            "key_b",
            "b",
            "shell_b",
            "blocked_ccw_deg",
            "blocked_cw_deg",
        ],
        mesh,
    )
    table(root, "start.csv", ["test", "key", "mark", "first_rotor_deg_from_print"], zero)
    table(
        root,
        "layouts.csv",
        ["test", "board", "place", "part", "mark", "key", "clockwise_deg", "guides"],
        all_rows,
    )


def motion(root, k, quick):
    runs = (
        trials(k, include_input=True)
        if k not in EXTRA
        else [(np.linspace(0.0, 360.0, 1441), lambda t: case(k, t))]
    )
    count = 0
    peak = 0.0
    for grid, fn in runs:
        if quick:
            grid = np.linspace(grid[0], grid[-1], min(7, len(grid)))
        rig = Bench(root, fn(grid[0]))
        for t in grid:
            rows = fn(t)
            clashes = rig.collisions(rows)
            assert not clashes, (k, t, clashes)
            peak = max(peak, max(graph(rows).values(), default=0.0))
            count += 1
    print(k, count, round(peak, 5), flush=True)
    return [k, count, round(peak, 5)]


def main():
    if not __debug__:
        raise SystemExit("Assertions are required. Do not run with -O.")
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("task", choices=["build", "check", "layout", "motion", "quick"])
    cli.add_argument("folder", type=Path)
    cli.add_argument("names", nargs="*")
    args = cli.parse_args()
    root = args.folder
    if args.task == "build":
        return build(root)
    if args.task == "check":
        return units(root)
    if args.task == "layout":
        return layouts(root)
    names = args.names or [*ALL, *DEMOS, *EXTRA]
    rows = [motion(root, k, args.task == "quick") for k in names]
    if not args.names:
        table(root, args.task + ".csv", ["case", "poses", "max_phase_error_tooth_deg"], rows)


if __name__ == "__main__":
    main()
