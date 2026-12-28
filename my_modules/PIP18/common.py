"""Direct consumers of the stock PIP18 v2 generator, licensed under MIT."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import numpy as np

HERE = Path(__file__).resolve().parent
PIP = HERE.parents[1] / "capsule" / "pip"
sys.path.insert(0, str(PIP))
import build as base  # noqa: E402  (local v2 modules after adding their path)
import geometry as g  # noqa: E402

RULES = json.loads((PIP / "port.json").read_text())
if (
    RULES["id"] != "Pocket Tsugite PIP18-v2-snap-prototype"
    or (g.A, g.D, g.N, g.Z) != (18.0, 20.15, 16, 12.0)
    or hashlib.sha256((PIP / "frame.scad").read_bytes()).hexdigest()
    != "3c890647ce73b8ca7ca0afc19ab12976ed078b6124edccc5c365e3cd1229862c"
):
    raise RuntimeError("Expected capsule/pip at circlemouth/tsugite-maze-pocket 9e4933d")


def scad(work, text, defs=()):
    """Reuse the result only for identical geometry and the pinned fork source."""
    source = "use <paths.scad>\nuse <frame.scad>\n" + text + "\n"
    filehash = hashlib.sha256(
        (HERE / "paths.scad").read_bytes() + source.encode() + str(defs).encode()
    ).hexdigest()[:20]
    path = work / (filehash + ".stl")
    if not path.is_file():
        work.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=work) as tmp:
            src = Path(tmp) / "model.scad"
            src.write_text(source)
            env = dict(os.environ, OPENSCADPATH=os.pathsep.join(map(str, [PIP, HERE])))
            run = subprocess.run(
                [
                    "openscad",
                    *[x for d in defs for x in ("-D", d)],
                    "--export-format",
                    "binstl",
                    "-o",
                    str(src.with_suffix(".stl")),
                    str(src),
                ],
                capture_output=True,
                text=True,
                env=env,
            )
            if run.returncode or "ERROR" in run.stderr or "WARNING" in run.stderr:
                raise RuntimeError(run.stderr)
            src.with_suffix(".stl").replace(path)
    return base.read(path)


def stock_frame(work, kind, span=0):
    return scad(work, "include <frame.scad>", (f'kind="{kind}"', f"span={span}"))


def shift(part, x):
    return part[0] + [x, 0, 0], part[1]


def read_mesh(path):
    """Load shells by first triangle, the same order used by the reference exporter."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    v, f = base.read(path)
    edges = np.column_stack((f.ravel(), np.roll(f, -1, axis=1).ravel()))
    n, ids = connected_components(
        coo_matrix((np.ones(len(edges)), edges.T), shape=(len(v), len(v))), directed=False
    )
    out = []
    for j in range(n):
        faces = f[ids[f[:, 0]] == j]
        idx, inv = np.unique(faces, return_inverse=True)
        out.append((v[idx], inv.reshape(-1, 3)))
    return out
