"""Create the selected units from scratch in a new output directory."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import json
from pathlib import Path
from common import base, g, scad, PIP, HERE
from extras.solid import mesh
from registry import audit_registry, DESIGNS, SHELLS, KEYS, REFERENCE, BATCHES, path
import variants
import plate


def export(k, root):
    work = root / ".cache"
    if k in DESIGNS:
        parts = [mesh(body) for body in DESIGNS[k](work)]
        assert len(parts) == SHELLS[k]
    elif k in REFERENCE:
        fixed = scad(work, "include <frame.scad>", (f'kind="{k}"', "span=0"))
        parts = [fixed, g.rotor(k.lower())]
    else:
        parts = variants.build(variants.VARIANTS[k], work)
        assert len(parts) == 3
    file = path(root, k)
    base.write(file, parts)
    target = root / "3MF" / (k + ".3mf") if k in KEYS else file.with_suffix(".3mf")
    plate.make(target, [file])
    return k


def main():
    if not __debug__:
        raise RuntimeError("Run without -O")
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--workers", type=int, default=4)
    args = cli.parse_args()
    if args.workers < 1:
        cli.error("--workers must be a positive integer")
    root = args.output.resolve()
    if root in (PIP, HERE) or PIP in root.parents or (root.exists() and any(root.iterdir())):
        cli.error("Use an empty directory outside capsule/pip")
    audit_registry()
    for folder in (".cache", "Checks", "Reference", "STL", "3MF", "Batch"):
        (root / folder).mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(args.workers) as pool:
        for k in pool.map(partial(export, root=root), KEYS + REFERENCE):
            print(k, flush=True)
    for k, group in BATCHES.items():
        plate.make(root / "Batch" / (k + ".3mf"), [path(root, n) for n in group])
    (root / "Checks" / "units.json").write_text(
        json.dumps(dict(ids=KEYS, layouts=BATCHES), indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
