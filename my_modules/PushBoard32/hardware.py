"""Direct mounting. No separate backing plate, loose axle, nut or sliding adapter."""

from functools import lru_cache
from pathlib import Path
import numpy as np
import manifold3d as m

from inventory import S, read, CATALOG, ALL, g, base, plate, bed_orientation
from extras.solid import cyl, box, mesh, solid
from couplers import LINKS, wheel, A_STEM
from marks import stamp
import dock

SEAT = dock.SEAT
BODY = tuple(ALL) + tuple(k for k in LINKS if k != "Relay")


@lru_cache(None)
def corner_pad():
    pads = box(5.65, 5.65, 9.52, 9.52, 0.90, SEAT - 0.90) ^ cyl(12.18, 1.10, SEAT - 1.0, n=160)
    return dock.blend([pads.rotate([0, 0, i * 90]) for i in range(4)])


@lru_cache(None)
def foot(latched):
    if latched:
        grip = dock.post()
    else:
        # Secondary key locates the long axis. No catches at this end.
        grip = m.Manifold.batch_hull(
            [dock.ex(dock.sq(7.86, 1.60), -0.9, 3.4), dock.ex(dock.sq(6.10, 1.20), 5.3, 5.4)]
        )
    return grip.translate([0, 0, SEAT]) + corner_pad()


@lru_cache(None)
def mount(x, y, dx, dy, latched=True):
    # Conical transition remains behind the gear teeth. A short guide may
    # be up to 9.8 mm off axis at L25, including the transverse offset.
    root = cyl(7.6, 0.32, 34.92, x, y, n=72)
    ring = cyl(12.18, 1.15, SEAT - 1.75, dx, dy, n=160)
    assert np.hypot(x - dx, y - dy) + 12.18 - 7.6 < SEAT - 1.75 - 35.24
    return m.Manifold.batch_hull([root, ring]) + foot(latched).translate([dx, dy, 0])


def cut_ports(u, frame):
    # Remove only the old frame ends. Gear and cam surfaces below z=12
    # retain their original geometry. Close the root of each old fork.
    for inlet, i, x, y, angle in u.ports:

        def locate(obj):
            return obj.rotate([0, 0, angle]).translate([x, y, 0])

        if inlet or x != 0.0:
            # On the wider or second shaft the root is already backed by
            # a web. Trim its ends and fill the narrow slot or socket lip.
            local = box(0.80, -4.90, 6.0, 4.90, 10.76, 12.70)
            cone = cyl(2.47, 10.76, 12.7, end=13.44, n=64)
            frame -= locate(box(5.99, -6.40, 12.04, 6.40, 13.0, 12.54))
            frame += locate(local ^ cone)
            continue
        frame -= locate(box(5.98, -6.40, 12.04, 6.40, 13.0, 12.54))
        if not inlet:
            # Cut off both flexible beams including their rounded root
            # before adding the continuous face. The old recess starts
            # at x=2.4. A plain, overlapping cone closes that region.
            frame -= locate(box(2.14, -4.92, 12.05, 4.92, 12.80, 12.54))
            local = box(1.90, -4.98, 6.0, 4.98, 10.98, 12.48)
            cone = cyl(2.46, 10.98, 12.48, end=13.75, n=72)
            frame += locate(local ^ cone)
    return frame


def contact(key):
    if key in LINKS:
        link = LINKS[key]
        return link.offset, [(link.offset, (0.0, 0.0))]
    u = CATALOG[key]
    a = u.offset
    b = [(a, (0.0, 0.0))]
    for x, y in u.stud():
        xx, yy = (16.2 * S, np.sign(y) * 12.82 * S) if key == "L25" else (u.span * S, 0.0)
        b.append((a + [xx, yy], (x, y)))
    return a, b


def make(key):
    offset, posts = contact(key)
    move = np.r_[offset, 0.0]
    if key in LINKS:
        frame = dock.spun([*g.spindle(True), (16.90, 6.50), (20.60, 6.50)], 96)
        if key == "RA":
            frame = dock.spun([(z / S, r / S) for z, r in A_STEM], 96)
        moving = [wheel(key)]
    else:
        u = CATALOG[key]
        old, *moving = read(key)
        frame = solid((np.round(old[0] - [u.origin, 0.0, 0.0], 5), old[1]))
        frame = cut_ports(u, frame)
        moving = [(v - [u.origin, 0.0, 0.0], f) for v, f in moving]
    assert not frame.is_empty(), (key, frame.status())
    frame = frame.scale([S] * 3).translate(move)
    prefix = frame.volume()
    for j, ((x, y), (dx, dy)) in enumerate(posts):
        frame += mount(float(x), float(y), dx, dy, j == 0)
    # In the slim Geneva family, the stationary output hub has room for the full ID.
    where = move.copy()
    if key in ("I04", "I05", "I06", "I07", "I08", "I09", "I10"):
        where[0] += u.span * S
    if key == "L25":
        # The fork exits sit behind two 18-tooth links. Relieve both
        # circular back shoulders for a straight-in stroke between them.
        frame -= box(41.14, -64.0, 82.0, 64.0, 38.0, 33.0)
    engraving = stamp(key).translate(where)
    loss = frame.volume() - (frame - engraving).volume()
    assert 0.60 * engraving.volume() < loss < 0.65 * engraving.volume(), (
        key,
        "mark outside spindle",
        loss,
        engraving.volume(),
    )
    frame -= engraving
    if key in LINKS:
        frame -= stamp(key, back=True).rotate([180, 0, 0]).translate([0, 0, SEAT + 1.65])
    assert frame.volume() > prefix
    parts = [mesh(frame)] + [(v * S + move, f) for v, f in moving]
    if key == "I02":
        # Merge sub-micrometre slivers before rounding to STL float32.
        parts[1] = mesh(solid(parts[1]).as_original().simplify(0.00002))
    return parts


def export(out, key, parts):
    dest = Path(out) / "STL" / (key + ".stl")
    dest.parent.mkdir(parents=True, exist_ok=True)
    base.write(dest, parts)
    with dest.open("r+b") as fd:
        fd.write(("PushBoard32  " + key + "  mm").encode().ljust(80, b" "))
    plate.make(dest.parents[1] / "3MF" / (key + ".3mf"), [dest])
    return dest


def produce(out, key):
    parts = make(key)
    path = export(out, key, bed_orientation(key, parts))
    return path, len(parts)
