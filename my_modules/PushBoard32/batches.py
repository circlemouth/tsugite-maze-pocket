"""Verified single-material build trays, with no print or filament commands."""

from io import BytesIO
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED
from pathlib import Path
import numpy as np
from inventory import plate, registered
from hardware import BODY
from board_examples import case


def list_for(k):
    return [p.code for p, _, _ in case(k)]


KITS = {
    "00_Fit": ["Grid11", "Relay"],
    "01_Try3": ["Grid43"] + list_for("Try3"),
    "02_Parallel": list_for("Parallel7") + ["L14"],
    "03_Fork": list_for("ForkDraw") + ["Join", "Join"],
    "04_Grips": ["Start", "Relay", "RA", "L01", "L02", "L08", "L19", "L27"],
    "05_Rods": ["Start", "Relay", "RA", "RD", "Half", "K03", "K09", "K08"],
    "06_Basic": list_for("Starter6"),
}
# Every library member exactly once, plus the dedicated transmission links.
for i in range(10):
    KITS["Set%02d" % (i + 1)] = list(BODY[7 * i : 7 * i + 7])


def check_kits():
    roster = registered()
    support = set("RA RB RC RD RE RF RG".split())
    assert not roster & support
    assert len(BODY) == len(set(BODY)) == 70 and set(BODY) == roster | support
    packed = [code for k, names in KITS.items() if k.startswith("Set") for code in names]
    assert len(packed) == len(set(packed)) == 70 and set(packed) == set(BODY)


check_kits()


def position(ids, meshes):
    # Pack shelves without turning a part. The bottom face remains at Z=0.
    lo = np.stack([meshes[i][0].min(axis=0)[:2] for i in ids]).astype(float)
    sz = np.stack([np.ptp(meshes[i][0].astype(float), axis=0)[:2] for i in ids])
    order = sorted(range(len(ids)), key=lambda j: (-sz[j, 1], -sz[j, 0]))
    space = plate.BED - 2 * plate.GAP
    best = None
    gap = plate.GAP + 1.0

    def arrange(j, rows, w, h):
        nonlocal best
        if h > space or max(w, default=0) > space:
            return
        cost = max(max(w, default=0), h) + 0.032 * (h + max(w, default=0))
        if best is not None and cost >= best[0]:
            return
        if j == len(order):
            best = (cost, [r.copy() for r in rows], w.copy(), h)
            return
        idx = order[j]
        width, height = sz[idx]
        visited = set()
        for i in range(len(rows)):
            if w[i] in visited:
                continue
            visited.add(w[i])
            rows[i].append(idx)
            w[i] += gap + width
            arrange(j + 1, rows, w, h)
            rows[i].pop()
            w[i] -= gap + width
        arrange(j + 1, rows + [[idx]], w + [width], h + height + (gap if rows else 0))

    arrange(0, [], [], 0.0)
    if best is None:
        raise ValueError(("does not fit", ids, sz))
    _, rows, widths, total = best
    xy = np.zeros_like(sz)
    top = (plate.BED + total) / 2
    for row, w in zip(rows, widths):
        height = sz[row[0], 1]
        x = (plate.BED - w) / 2
        for idx in sorted(row):
            xy[idx] = [x, top - height / 2 - sz[idx, 1] / 2]
            x += sz[idx, 0] + gap
        top -= height + gap
    return xy - lo


def pack(folder, k, names):
    table = {n: i for i, n in enumerate(dict.fromkeys(names), 1)}
    ids = [table[n] for n in names]
    meshes = {i: plate._read(folder / "STL" / (name + ".stl")) for name, i in table.items()}
    loc = position(ids, meshes)
    objects = "".join(plate._object(i, n, *meshes[i]) for n, i in table.items())
    build = "".join(
        f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x:.8f} {y:.8f} 0"/>'
        for i, (x, y) in zip(ids, loc)
    )
    model = f'<model unit="millimeter" xml:lang="ja-JP" xmlns="{plate.CORE}"><resources>{objects}</resources><build>{build}</build></model>'
    dst = BytesIO()
    with ZipFile(dst, "w") as zipfile:
        for filename, value in [
            ("[Content_Types].xml", plate.TYPES),
            ("_rels/.rels", plate.RELS),
            (plate.MODEL, model),
        ]:
            info = ZipInfo(filename, date_time=(1980, 1, 1, 0, 0, 0))
            info.create_system = 3
            info.external_attr = 0o100644 << 16
            zipfile.writestr(info, value.encode(), compress_type=ZIP_DEFLATED, compresslevel=8)
    blob = dst.getvalue()
    plate._verify(blob, ids, meshes)
    dest = folder / "3MF" / (k + ".3mf")
    dest.write_bytes(blob)
    print(k, len(names), len(blob), flush=True)


if __name__ == "__main__":
    import sys

    for k in sys.argv[2:] or KITS:
        pack(Path(sys.argv[1]), k, KITS[k])
