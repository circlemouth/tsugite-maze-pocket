"""Verify a generated set and optionally compare its triangles to released 3MF."""

import json
from argparse import ArgumentParser
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from hashlib import sha256
from pathlib import Path

import layers
import numpy as np
from common import PIP, RULES, read_mesh
from extras.gauges import raw_minimum
from registry import REFERENCE
from screen import check_plate, table

from generate import export as prior_export
from verify import compare_plate

from .coverage import captures, neutral, phases
from .fit import fit
from .generate import IDS, LINKS, contract, inventory, lookup, path, plates
from .insertion import insertion
from .interfaces import joints
from .limits import checks, port_play
from .motion import trace
from .trains import DEMOS, assembly


def inspect_unit(key, root):
    u = lookup[key]
    file = path(root, key)
    a = layers.audit(file)
    parts = read_mesh(file)
    first = u.runs[0]
    assert (
        len(parts)
        == len(u.drive(first.start, first.mode))
        == a["shells"]
        == len(a["bed_shell_islandcount_area"])
    ), key
    assert not (a["floating_z_shell_area"] or a["unseen_shells"] or a["touch_z_pair_area"]), key
    for v, f in parts:
        assert v[:, 2].min() == 0, key
        p, q, r = v[f].transpose(1, 0, 2)
        assert np.einsum("ij,ij->", p, np.cross(q, r)) > 0, key
    gap = raw_minimum(file, a)
    a["raw_min_xy_mm"] = gap
    peak = max((v[-1] for v in a["beyond_reach_z_shell_area"]), default=0.0)
    assert gap >= RULES["quality"]["min_print_xy"] and peak < 0.04, (key, gap, peak)
    size = np.ptp(np.concatenate([v for v, f in parts]), axis=0).round(4)
    row = dict(
        id=key,
        mechanism=u.family,
        route=u.route,
        shells=len(parts),
        layers=a["layers"],
        x_mm=size[0],
        y_mm=size[1],
        z_mm=size[2],
        min_xy_mm=round(gap, 6),
        peak_excess_mm2=peak,
        floating=0,
        touch=0,
        **fit(u, parts),
    )
    return a, dict(
        geometry=[row],
        joints=joints(u, root),
        motion=trace(u, root),
        retention=captures(u, parts),
        limits=checks(u, root),
        independent=phases(u, root),
        neutral=neutral(u, parts),
    )


def layout(file, compare):
    plate, meshes = file
    # check_plate also rejects flipped, duplicated, open and degenerate facets.
    check_plate(plate.stem, meshes, plate)
    if plate.stem in REFERENCE:
        compare_plate(PIP / "plates" / plate.name, meshes)
        return ""
    dest = compare / plate.name if compare else plate
    if compare:
        compare_plate(dest, meshes)
    return f"{sha256(dest.read_bytes()).hexdigest()}  plates/{plate.name}\n"


def main():
    if not __debug__:
        raise RuntimeError("Run without -O")
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--compare", type=Path, help="flat directory of released plates")
    cli.add_argument("--workers", type=int, default=4)
    args = cli.parse_args()
    if args.workers < 1:
        cli.error("--workers must be a positive integer")
    root = args.output.resolve()
    out = root / "Checks"
    scope = out / "scope.json"
    scope.write_text('{"status":"unchecked"}\n')
    contract()
    before = inventory(root)
    assert json.loads((out / "units.json").read_text()) == json.loads(json.dumps(before))
    if args.compare:
        assert {p.name for p in args.compare.glob("*.3mf")} == {
            p.name for p, _ in plates(root) if p.stem not in REFERENCE
        }
    earlier = root / ".cache" / "earlier"
    for sub in ("STL", "3MF"):
        (earlier / sub).mkdir(parents=True, exist_ok=True)
    for code in ("K01", "K08"):
        prior_export(code, earlier)
    tables = {}
    audit = {}
    with ProcessPoolExecutor(args.workers) as pool:
        hashes = list(pool.map(partial(layout, compare=args.compare), plates(root)))
        print("plates", len(hashes), flush=True)
        for facts, rows in pool.map(partial(inspect_unit, root=root), IDS):
            row = rows["geometry"][0]
            audit[row["id"]] = facts
            print(
                row["id"],
                row["min_xy_mm"],
                row["ball_mm"],
                sum(r["poses"] for r in rows["motion"]),
                flush=True,
            )
            for name, data in rows.items():
                tables.setdefault(name, []).extend(data)
        tables["assemblies"] = []
        for row in pool.map(partial(assembly, root=root), DEMOS):
            tables["assemblies"].append(row)
            print(row["name"], row["poses"], flush=True)
        tables["insertion"] = []
        for rows in pool.map(partial(insertion, root=root), DEMOS):
            tables["insertion"].extend(rows)
    assert len(tables["insertion"]) == sum(r["connections"] for r in tables["assemblies"])
    assert before == inventory(root)
    assert {k for row in tables["assemblies"] for k in row["units"].split() if k in IDS} == set(IDS)
    tables["port_play"] = port_play(root)
    layouts = {r["units"] for r in tables["assemblies"]}
    current = {row for row in layouts if not any(k.startswith("K") for k in row.split())}
    assert len(current) == len(IDS) and len(layouts) == len(current) + 2
    # A single stock-parts tray plus one of each L part must be both
    # sufficient and free of surplus when layouts are tried one at a time.
    needed = Counter()
    for sequence in current:
        needed |= Counter(sequence.split())
    assert needed == Counter(IDS + LINKS), needed
    for name, rows in tables.items():
        table(out / (name + ".csv"), rows)
    (out / "layers.json").write_text(json.dumps(audit, indent=1) + "\n")
    (out / "plates.sha256").write_text("".join(sorted(hashes)))
    status = dict(
        scope="mesh, layout and sampled kinematics",
        units=len(audit),
        plates=len(hashes),
        new_plates=sum(bool(h) for h in hashes),
        ports=len(tables["joints"]),
        pull_groups=len(tables["retention"]),
        probes=len(tables["limits"]),
        port_play_probes=len(tables["port_play"]),
        assemblies=len(DEMOS),
        insertion_steps=len(tables["insertion"]),
        distinct_layouts=len(layouts),
        layouts_without_earlier_parts=len(current),
        compared_plates=bool(args.compare),
        physical_test="not_tested",
        slice_check="separate",
        print_approval=False,
    )
    for name in ("motion", "independent", "assemblies", "insertion"):
        status[name + "_poses"] = sum(r["poses"] for r in tables[name])
    scope.write_text(json.dumps(status, indent=2) + "\n")
    print(status)


if __name__ == "__main__":
    main()
