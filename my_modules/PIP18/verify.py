"""Verify a fresh build, optionally including the checked-in 3MF collection."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import combinations
import json
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile
import numpy as np

from common import read_mesh
from registry import KEYS, REFERENCE, BATCHES, audit_registry, inventory, path, VARIANTS
from screen import table, check_plate
from extras.gauges import geometry, joints, interface
from extras.motion_check import body, set_pose, clash, trace
from extras.retention import retention
from extras.stops import stops
from joints import neighbors
from examples import comparisons, trial
import variants
import plate


def trace_variant(k, root):
    u = VARIANTS[k]
    adj = neighbors(u)
    model = read_mesh(path(root, k))
    relay = read_mesh(path(root, "Relay"))
    items = list(map(body, model + relay * len(adj)))
    fixed = [0, *range(len(model), len(items), 2)]
    pairs = [
        (i, j) for i, j in combinations(range(len(items)), 2) if not (i in fixed and j in fixed)
    ]
    angles = np.linspace(0.0, 360.0, 721)
    for t in angles:
        states = variants.with_relays(u, adj, t)
        assert len(items) == len(states)
        for obj, state in zip(items, states):
            set_pose(obj, state)
        for i, j in pairs:
            assert not clash(items[i], items[j]), (k, t, i, j)
    return dict(
        id=k,
        from_deg=0,
        to_deg=360,
        step_deg=0.5,
        poses=len(angles),
        pairs=len(pairs),
        unexpected_contacts=0,
        relays=len(adj),
        notes="",
    )


def inspect_unit(key, root):
    shape, facts = geometry(key, root)
    snap = joints(key, root)
    movement = trace_variant(key, root) if key in VARIANTS else trace(key, root)
    pull, take = retention(key, root)
    return shape, facts, snap, movement, pull, take, stops(key, root)


def canonical(vertices, faces):
    """Allow only changes to vertex order or face order. Retain triangle winding."""
    order = np.lexsort(vertices.T[::-1])
    faces = np.argsort(order)[faces]
    indices = (np.argmin(faces, axis=1)[:, None] + np.arange(3)) % 3
    faces = faces[np.arange(len(faces))[:, None], indices]
    return vertices[order], faces[np.lexsort(faces.T[::-1])]


def compare_plate(dest, files):
    # CGAL may permute triangle order. Compare the geometry exactly and
    # pass the original ordering into the v2 archive and layout verifier.
    with ZipFile(dest) as arc:
        xml = ET.fromstring(arc.read(plate.MODEL))
    index = {f: i for i, f in enumerate(dict.fromkeys(files), 1)}
    assert len(xml[0]) == len(index)
    meshes = {}
    for obj, f in zip(xml[0], index):
        assert f.stem == obj.get("name")
        points, tris = obj[0]
        v = np.array([[p.get(k) for k in ("x", "y", "z")] for p in points], np.float32)
        t = np.array([[b.get(k) for k in ("v1", "v2", "v3")] for b in tris], np.int64)
        assert (t >= 0).all() and (t < len(v)).all()
        expected = canonical(*plate._read(f))
        actual = canonical(v, t)
        assert all(np.array_equal(a, b) for a, b in zip(expected, actual)), dest
        meshes[index[f]] = (v, t)
    plate._verify(dest.read_bytes(), [index[f] for f in files], meshes)


def main():
    if not __debug__:
        raise RuntimeError("Run without -O")
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--compare", type=Path, help="directory with the distributed plates")
    cli.add_argument("--workers", type=int, default=4)
    a = cli.parse_args()
    if a.workers < 1:
        cli.error("--workers must be a positive integer")
    root = a.output.resolve()
    out = root / "Checks"
    audit_registry()
    initial = inventory(root)
    (out / "scope.json").write_text('{"status":"unchecked"}\n')
    for name, group in BATCHES.items():
        check_plate(name, [path(root, k) for k in group], root / "Batch" / (name + ".3mf"))
    for name in REFERENCE:
        file = path(root, name)
        check_plate(name, [file], file.with_suffix(".3mf"))
    if a.compare:
        contents = {**{k: [k] for k in KEYS}, **BATCHES}
        assert {p.stem for p in a.compare.glob("*.3mf")} == set(contents)
        for name, group in contents.items():
            compare_plate(a.compare / (name + ".3mf"), [path(root, k) for k in group])
        print("All released 3MF objects match the regenerated meshes.", flush=True)
    low, bound = interface()
    rows, checks, snaps, runs, pulls, contacts, ends = [], {}, [], [], [], [], []
    with ProcessPoolExecutor(a.workers) as pool:
        for shape, facts, snap, move, pull, take, stop in pool.map(
            partial(inspect_unit, root=root), KEYS
        ):
            key = shape["id"]
            for entry in snap:
                entry.update(port_gear_gap_mm=low, port_bound_mm=bound)
            rows.append(shape)
            checks[key] = facts
            snaps.extend(snap)
            runs.append(move)
            pulls.extend(pull)
            if take:
                contacts.append(take)
            ends.extend(stop)
            print(key, shape["min_xy_mm"], shape["ball_mm"], move["poses"], flush=True)
        trains = list(pool.map(partial(trial, root=root), ("K03", "K09")))
    curves = comparisons()
    assert initial == inventory(root)
    for k, values in [
        ("assemblies", trains),
        ("comparisons", curves),
        ("geometry", rows),
        ("joints", snaps),
        ("motion", runs),
        ("retention", pulls),
        ("first_contact", contacts),
        ("travel_stops", ends),
    ]:
        table(out / (k + ".csv"), values)
    (out / "layers.json").write_text(json.dumps(checks, indent=1) + "\n")
    state = dict(
        scope="exported_geometry_layout_and_sampled_motion",
        units=len(rows),
        ports=len(snaps),
        physical_test="not_tested",
        print_approval=False,
        stl_and_layout="checked",
        slice_check="separate",
        individual_poses=sum(t["poses"] for t in runs),
        assembly_poses=sum(t["poses"] for t in trains),
        sha256=initial,
    )
    (out / "scope.json").write_text(json.dumps(state, indent=2) + "\n")
    print("CAD checks complete. Physical validation pending.")


if __name__ == "__main__":
    main()
