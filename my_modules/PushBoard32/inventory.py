"""Read only the individual single-object plate files published in this repo."""

from dataclasses import dataclass
from pathlib import Path
from functools import lru_cache
from xml.etree import ElementTree as ET
from zipfile import ZipFile
import sys
import csv
import json
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

ROOT = Path(__file__).resolve().parents[2]
PIP18 = ROOT / "my_modules" / "PIP18"
if PIP18.is_dir():
    sys.path.insert(0, str(PIP18))
from common import PIP, base, g, HERE  # noqa: E402
import plate  # noqa: E402
from registry import KEYS  # noqa: E402
from combinations.generate import lookup  # noqa: E402
from extras.law import SPAN  # noqa: E402
from variants import VARIANTS  # noqa: E402

PITCH = 32.0
S = PITCH / g.A
ROUTES = {"Left": (90,), "Right": (-90,), "Split": (90, -90)}
ALL = tuple(base.models) + KEYS + tuple(lookup)
assert len(set(ALL)) == len(ALL) == 63


def registered():
    # The original stock order is also the immutable S01–S18 legend.
    stock = (
        "Start Relay Slide Rock Straight Left Right Split Half Double "
        "TwoFifths FiveHalves Ratio17 Ratio30 Pulse TwinPulse Geneva Orbit"
    ).split()
    assert list(base.models) == stock
    names = stock.copy()
    for index in (HERE / "Index.csv", HERE / "combinations" / "Index.csv"):
        with index.open(encoding="utf-8-sig", newline="") as ff:
            names.extend(row["ID"] for row in csv.DictReader(ff))
    assert len(names) == len(set(names)) == 63 and set(names) == set(ALL)
    return set(names)


@dataclass(frozen=True)
class Unit:
    code: str
    source: Path
    origin: float
    span: float
    ports: tuple  # (inlet, shell ID, x, y, outward direction) in shaft-local PIP18 coordinates

    @property
    def offset(self):
        # L01 must mesh directly with the narrow-stroke follower.
        return np.array([PITCH - S * self.span if self.code == "L01" else 0.0, 0.0])

    def stud(self):
        if self.span:
            return [(PITCH, 0.0)] if self.code != "L25" else [(PITCH, PITCH), (PITCH, -PITCH)]
        return []


def describe(k):
    if k in lookup:
        u = lookup[k]
        return Unit(
            k, HERE / "combinations" / "plates" / (k + ".3mf"), 0.0, u.span, tuple(u.sockets)
        )
    span = 0.0
    outlets = []
    if k in KEYS:
        source = HERE / "plates" / (k + ".3mf")
        if k in VARIANTS:
            u = VARIANTS[k]
            span = u.span
            outlets = u.ports
        else:
            span = SPAN.get(k, 0.0)
            if span:
                outlets = [(1, 0)]
    else:
        source = PIP / "plates" / (k + ".3mf")
        assert k in base.models
        if k in ["Relay", "Start"]:
            outlets = [(0, 0)]
        if k in base.plain or k == "Geneva":
            span = 18.0
        if k in base.plain:
            outlets = [(1, a) for a in ROUTES.get(k, (0,))]
        if k in base.sets:
            span = 20.15
            outlets = [(1, 0)]
    return unit(k, source, span, outlets, k != "Start")


def unit(k, path, d, outlets, inlet):
    origin = 0.0 if k.startswith("K") else -d / 2
    ports = [(True, 1, 0.0, 0.0, 180)] if inlet else []
    ports.extend((False, i + 1, i * d, 0.0, a) for i, a in outlets)
    return Unit(k, path, origin, d, tuple(ports))


CATALOG = {k: describe(k) for k in ALL}


def supplement(folder):
    for k, (d, outlets, inlet) in json.loads((folder / "units.json").read_text()).items():
        if k in ALL:
            raise ValueError(k)
        CATALOG[k] = unit(k, folder / "3MF" / (k + ".3mf"), d, outlets, inlet)


@lru_cache(maxsize=16)
def read(k):
    source = CATALOG[k].source
    with ZipFile(source) as zf:
        model = ET.fromstring(zf.read(plate.MODEL))
        resources, build = model
        assert model.get("unit") == "millimeter" and len(resources) == len(build) == 1
        obj = resources[0]
        assert obj.get("name") == k and obj.get("id") == build[0].get("objectid")
        # Discard the slicer-bed translation. No scale or rotation permitted.
        transform = np.fromstring(build[0].get("transform"), sep=" ")
        assert np.array_equal(transform[:9], np.eye(3).ravel()) and transform[11] == 0
        vert, tri = obj[0]
        v = np.array([[row.get(c) for c in "xyz"] for row in vert], np.float32).astype(float)
        f = np.array([[row.get(c) for c in ("v1", "v2", "v3")] for row in tri], np.int64)
    edges = np.column_stack((f.ravel(), np.roll(f, -1, axis=1).ravel()))
    n, labels = connected_components(
        coo_matrix((np.ones(len(edges)), edges.T), shape=(len(v), len(v))), directed=False
    )
    parts = []
    for j in range(n):
        ix, inv = np.unique(f[labels[f[:, 0]] == j], return_inverse=True)
        parts.append((v[ix], inv.reshape(-1, 3)))
    assert len(parts) > 1 and parts[0][0][:, 2].max() > 22.0
    return parts


def bed_orientation(k, parts):
    # Half-turn around Z, self-inverse. Avoid a slicer spacing error
    # in the centre of these two individual 256 mm print beds.
    if k in ("L02", "L07"):
        return [(v * [-1.0, -1.0, 1.0], f) for v, f in parts]
    return parts
