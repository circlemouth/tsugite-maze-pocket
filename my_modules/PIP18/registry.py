"""PIP18 v2 extension set. IDs describe separate units, not plate instances."""

from collections import Counter
from hashlib import sha256
from common import PIP, RULES
from variants import VARIANTS
from extras import planar, ellipse, axial, chain
from extras.law import SHELLS

DESIGNS = {
    "K01": planar.racks,
    "K02": planar.parallelogram,
    "K03": ellipse.elliptical,
    "K04": axial.screw,
    "K05": planar.ratchet,
    "K06": axial.cycloid,
    "K07": planar.dog,
    "K08": axial.slider,
    "K09": chain.chain,
    "K10": planar.gondolas,
}
# family, existing units in capsule/pip, distinguishing motion.
# One model per family. The exception requires a different motion law,
# with the core and added members together limited to two or three.
ADMISSIONS = {
    "K01": ("opposed_racks", (), "opposed linear motion"),
    "K02": ("parallel_link", (), "two cranks keep a bar parallel"),
    "K03": ("elliptical_pair", (), "cyclic velocity ratio"),
    "K04": ("lead_screw", (), "axial motion of a keyed nut"),
    "K05": ("ratchet", (), "one-way pawl"),
    "K06": ("cycloid", (), "seven lobes against eight pins"),
    "K07": ("dog_coupling", (), "free rotation before pickup"),
    "K08": ("slider_crank", (), "pinned rod and guided slider"),
    "K09": ("chain", (), "closed loop with twelve articulated links"),
    "K10": ("gondolas", (), "independent gravity pivots"),
    "E08": ("intermittent", ("Pulse", "TwinPulse"), "unequal advances of 72 and 108 degrees"),
    "F06": ("sliding_cam", ("Slide",), "three strokes per revolution"),
    "G06": ("rocking_cam", ("Rock",), "three swings per revolution"),
    "H01": ("split", ("Split",), "simultaneous direct and counter-rotating reduced paths"),
    "I03": ("geneva", ("Geneva",), "two steps separated by 135 and 225 degrees"),
}
KEYS = tuple(ADMISSIONS)
REFERENCE = ("Start", "Relay")
TRAYS = {
    "Tray1": ["K01", "K02", "K03", "K04", "K05", "Relay"],
    "Tray2": ["K06", "K07", "K08", "K09", "K10", "Relay"],
    "Tray3": ["E08", "F06", "G06", "H01", "I03", "Start"],
}
# Alternative 6-up plate. Replace the middle gear pair with the chain.
BATCHES = {**TRAYS, "Try6": ["Start", "Relay", "K03", "Relay", "K08", "K09"]}


def audit_registry():
    assert set(KEYS) == set(DESIGNS) | set(VARIANTS)
    assert set(DESIGNS) == set(SHELLS) and set(DESIGNS).isdisjoint(VARIANTS)
    families = {}
    for k, (family, previous, motion) in ADMISSIONS.items():
        assert all((PIP / "plates" / (n + ".3mf")).exists() for n in previous)
        group = families.setdefault(family, {"existing": set(), "motion": []})
        group["existing"].update(previous)
        group["motion"].append(motion)
    for group in families.values():
        laws = group["motion"]
        assert len(group["existing"]) + len(laws) <= 3
        assert all(laws) and len(set(laws)) == len(laws)
    chosen = [n for plate in TRAYS.values() for n in plate if n not in REFERENCE]
    assert Counter(chosen) == Counter(KEYS)
    for plate in BATCHES.values():
        assert len(plate) >= RULES["print"]["minimum_batch"]
        assert set(plate) <= set(KEYS + REFERENCE)


def path(root, k):
    if k not in KEYS + REFERENCE:
        raise KeyError(k)
    return root / ("STL" if k in KEYS else "Reference") / (k + ".stl")


def inventory(root):
    expected = {
        "STL": {k + ".stl" for k in KEYS},
        "3MF": {k + ".3mf" for k in KEYS},
        "Reference": {k + ext for k in REFERENCE for ext in (".3mf", ".stl")},
        "Batch": {k + ".3mf" for k in BATCHES},
    }
    values = {}
    for folder, names in expected.items():
        actual = {f.name for f in (root / folder).iterdir() if f.suffix.lower() in (".stl", ".3mf")}
        assert names == actual, (folder, names ^ actual)
        for name in sorted(names):
            f = root / folder / name
            values[f.relative_to(root).as_posix()] = sha256(f.read_bytes()).hexdigest()
    assert len(set(values.values())) == len(values)
    return values
