"""Regenerate the thirty units and plates in an empty directory."""

import json
from argparse import ArgumentParser
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from hashlib import sha256
from pathlib import Path

import plate
from common import HERE, PIP, RULES, base
from extras.solid import mesh
from registry import KEYS, REFERENCE

from generate import export as reference

from .library import lookup, units

IDS = tuple(u.code for u in units)
TRAYS = {f"Set{i + 1}": IDS[6 * i : 6 * i + 6] for i in range(5)}
# A kit includes one complete chain and alternative, swappable units.
KITS = {
    "Bench9": "Start Relay L02 Relay L19 L01 L08 L27 L29",
    "Match9": "Start Relay L16 Relay Start L06 L07 L20 L21",
    "Route9": "Start Relay L25 Relay L10 Relay L03 L04 L26",
    "Gate6": "Start Relay L05 Relay L30 L28",
    "Pulse6": "Start Relay L18 Relay L17 L23",
    "Space9": "Start Relay L09 Relay L12 Relay L24 L13 L22",
    "Loops6": "Start Relay L15 Relay L14 L11",
}
KITS = {k: tuple(v.split()) for k, v in KITS.items()}
# A single-plate alternative for the longer two-branch example. It
# reuses four existing mechanisms, and is not part of either full set.
FEATURE = {"Fork9": tuple("Start Relay L25 Relay L10 Relay Relay L01 L27".split())}
# Share two handles and four slim relays between builds of the five Set plates.
LINKS = ("Start",) * 2 + ("Relay",) * 4
BATCHES = {**TRAYS, **KITS, **FEATURE, "Link6": LINKS}


def contract():
    assert IDS == tuple(f"L{j:02d}" for j in range(1, 31))
    assert len(set(u.family for u in units)) == len(IDS)
    assert set(IDS).isdisjoint(KEYS + REFERENCE)
    assert all((PIP / "plates" / (k + ".3mf")).is_file() for k in REFERENCE)
    assert len(BATCHES) == len(TRAYS) + len(KITS) + len(FEATURE) + 1
    for members in BATCHES.values():
        assert len(members) in (6, 9) and len(members) >= RULES["print"]["minimum_batch"]
        assert set(members) <= set(IDS + REFERENCE)
    for group in [TRAYS, KITS]:
        count = Counter()
        for members in group.values():
            count.update(k for k in members if k in IDS)
        assert count == Counter(IDS)
    for u in units:
        assert u.route in ("start", "through", "forward", "switch", "end", "twin")
        assert len(set((x, y, a) for _, _, x, y, a in u.sockets)) == len(u.sockets)


def path(root, code):
    if code not in IDS + REFERENCE:
        raise KeyError(code)
    return root / ("STL" if code in IDS else "Reference") / (code + ".stl")


def single(root, code):
    if code not in IDS + REFERENCE:
        raise KeyError(code)
    return root / ("3MF" if code in IDS else "Reference") / (code + ".3mf")


def plates(root):
    for code in IDS + REFERENCE:
        yield single(root, code), [path(root, code)]
    for name, group in BATCHES.items():
        yield root / "Batch" / (name + ".3mf"), [path(root, code) for code in group]


def inventory(root):
    return dict(
        ids=IDS,
        layouts=BATCHES,
        reference=REFERENCE,
        stl_sha256={k: sha256(path(root, k).read_bytes()).hexdigest() for k in IDS + REFERENCE},
        plates_sha256={f.stem: sha256(f.read_bytes()).hexdigest() for f, _ in plates(root)},
    )


def export(code, root):
    if code in REFERENCE:
        return reference(code, root)
    unit = lookup[code]
    parts = [mesh(obj) for obj in unit.build(root / ".cache")]
    assert len(parts) == len(unit.drive(unit.runs[0].start, unit.runs[0].mode))
    file = path(root, code)
    base.write(file, parts)
    plate.make(single(root, code), [file])
    return code


def main():
    if not __debug__:
        raise RuntimeError("Run without -O")
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--workers", type=int, default=4)
    a = cli.parse_args()
    root = a.output.resolve()
    if (
        a.workers < 1
        or root in (PIP, HERE)
        or PIP in root.parents
        or (root.exists() and (not root.is_dir() or any(root.iterdir())))
    ):
        cli.error("Choose a positive worker count and an empty output outside capsule/pip")
    contract()
    for folder in (".cache", "3MF", "STL", "Batch", "Reference", "Checks"):
        (root / folder).mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(a.workers) as pool:
        for code in pool.map(partial(export, root=root), IDS + REFERENCE):
            print(code, flush=True)
    for name, group in BATCHES.items():
        plate.make(root / "Batch" / (name + ".3mf"), [path(root, k) for k in group])
    (root / "Checks" / "units.json").write_text(json.dumps(inventory(root), indent=2) + "\n")


if __name__ == "__main__":
    main()
