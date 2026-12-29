"""Stencil legends with connected first layers. Units are millimetres."""

from functools import lru_cache
from shapely.geometry import LineString
from shapely import union_all
from inventory import base
from dock import ex, blend

# Digit pairs encode X and Y from (0,0) to (2,4). Y increases downwards
# as seen from the bed-facing end of each spindle.
LETTERS = {
    "0": "010020240403",
    "1": "011014 0424",
    "2": "002022020424",
    "3": "00202404 0222",
    "4": "000222 2024",
    "5": "200002222404",
    "6": "200004242202",
    "7": "002004",
    "8": "0020240400 0222",
    "9": "042420000222",
    "A": "0401102124 0323",
    "B": "0004 00102112231404 0212",
    "C": "20000424",
    "D": "00041423211000",
    "E": "20000424 0212",
    "F": "200004 0212",
    "G": "2000042422",
    "H": "0004 2024 0222",
    "I": "0020 1014 0424",
    "J": "0020240403",
    "K": "0004 200224",
    "L": "000424",
    "S": "200002222404",
    "R": "0004 0020220224",
}
CLOSED = {"0": "0020240400", "6": "200004242202", "8": "0020240400 0222", "9": "042420000222"}


def caption(key):
    if key == "Relay":
        return "R"
    if key in base.models:
        return "S%02d" % (base.models.index(key) + 1)
    return key


def planar(name, s, w, step, back=False):
    curves = []
    for i, c in enumerate(name):
        dx = step * (i - (len(name) - 1) / 2)
        strokes = CLOSED.get(c, LETTERS[c]) if back else LETTERS[c]
        pieces = []
        for stroke in strokes.split():
            xy = [
                (s * (int(x) - 1) + dx, s * (int(y) - 2) - 1.16)
                for x, y in zip(stroke[0::2], stroke[1::2])
            ]
            pieces.append(LineString(xy).buffer(w / 2, quad_segs=4))
        shape = union_all(pieces)
        if not back:
            from shapely.geometry import box

            if c in "689B":
                # Two short slots keep the counters attached to the rest of the cap.
                if c in "89":
                    shape = shape - box(dx - 0.38, -6, dx + 0.38, -2.18)
                if c in "68":
                    shape = shape - box(dx - 0.38, -0.15, dx + 0.38, 1.0)
                if c == "B":
                    for level in [-1.16 - s, -1.16 + s]:
                        shape = shape - box(
                            dx - s - 0.38, level - 0.355, dx - s + 0.38, level + 0.355
                        )
            if c in "AD":
                shape = shape - box(dx - s - 0.48, -1.54, dx - s + 0.48, -0.78)
        curves.append(shape)
    length = 2.44
    y, h = 2.62, 0.85
    curves.extend(
        q.buffer(w * 0.66, quad_segs=4)
        for q in [
            LineString([(-length, y), (length, y)]),
            LineString([(length - 1.23, y - h), (length, y), (length - 1.23, y + h)]),
        ]
    )
    return union_all(curves)


@lru_cache(None)
def stamp(key, back=False):
    name = caption(key)
    if len(name) < 3 and not back:
        return arrow().scale([1, 1, 1] if key == "RA" else [1.86, 1.86, 1])
    small = key in ["Orbit", "I04", "I05", "I06", "I07", "I08", "I09", "I10"]
    s, w, step = (0.718, 0.5, 2.54) if small else (0.80, 0.56, 2.90)
    if back:
        s, w, step = (0.93, 0.63, 3.26)
    shapes = planar(name, s, w, step, back)
    return blend([ex(p, -0.25, 0.41) for p in getattr(shapes, "geoms", [shapes])])


def arrow():
    p = union_all(
        [
            LineString([(-1.05, 0), (1.05, 0)]).buffer(0.235, quad_segs=5),
            LineString([(0.14, -0.71), (1.05, 0), (0.14, 0.71)]).buffer(0.235, quad_segs=5),
        ]
    )
    return ex(p, -0.25, 0.41)
