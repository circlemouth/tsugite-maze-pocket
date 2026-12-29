"""Plain 32 mm socket arrays and a low, integral two-socket seam lock."""

from functools import lru_cache
from pathlib import Path
import dock
from hardware import export, corner_pad, SEAT
from extras.solid import mesh
from inventory import PITCH

TILES = {
    "Grid11": (1, 1),
    "Grid43": (4, 3),
    "Grid63": (6, 3),
    "Grid73": (7, 3),
    "Grid65": (6, 5),
    "Grid75": (7, 5),
}


@lru_cache(None)
def tie():
    # Keep a whole row available for the two keys. The strap stays behind
    # the moving shells. It grips only the rigid corners of the two holes.
    from shapely.geometry import box

    beam = dock.ex(box(-16.0, -8.5, 16.0, 8.5).buffer(3.5, quad_segs=10), 0.0, 3.60)
    for x in [-PITCH / 2, PITCH / 2]:
        pad = dock.m.Manifold.cylinder(3.60, 12.18, 12.18, 160)
        pedestal = pad + corner_pad().translate([0, 0, 4.2 - SEAT])
        beam += (pedestal + dock.post().translate([0, 0, 4.20])).translate([x, 0, 0])
    return beam


@lru_cache(None)
def build(k):
    return tie() if k == "Join" else dock.board(*TILES[k])


def make_tiles(root):
    for k in [*TILES, "Join"]:
        obj = build(k)
        export(root, k, [mesh(obj)])
        print(k, obj.bounding_box(), flush=True)


if __name__ == "__main__":
    import sys

    make_tiles(Path(sys.argv[1]))
