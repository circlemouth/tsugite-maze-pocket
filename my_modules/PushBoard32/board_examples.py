"""Extra trains that combine the core, K and L libraries on the same tile."""

from dataclasses import replace
import numpy as np
from arrangements import Place, train, relays, driven, fixture, unique_holes, span_bounds
from inventory import CATALOG
from combinations.trains import DEMOS


def unit(k, t, x, y=0, h=0, mode=0):
    states, field = driven(k, t, mode)
    return Place(k, x, y, h), states, field


def start(t):
    return [unit("Start", t, 0), relays("Relay", t, 1, 0)]


def parallel(t, stop="K08"):
    # The near axle sends a 1:1 turn down to the legs. The second
    # sends a 14:25 reversed rotation to the slider crank on the right.
    split = unit("H01", t, 2)
    u = split[1][2][0]
    return start(t) + [
        split,
        relays("RA", u, 4, 0),
        unit(stop, u, 5),
        relays("Relay", t, 2, 1, 90),
        unit("L10", t, 2, 2, 90),
    ]


def rod(k, t):
    drive = unit(k, t, 2)
    a = drive[1][2][0]
    link = "RD" if k == "K09" else "RA"
    return start(t) + [drive, relays(link, a, 4, 0), unit("K08", a, 5)]


def pair(t):
    return start(t) + [unit("Split", t, 2), unit("Slide", t, 3, 1, 90), unit("Rock", t, 3, -1, 270)]


def corner(t, k):
    h = 90 if k == "Left" else 270
    return start(t) + [unit(k, t, 2), unit("K08", t, 3, 1 if h == 90 else -1, h)]


def straight(t):
    return [unit("Start", t + 11.25, 0), unit("Straight", -t, 1), unit("Slide", -t, 3)]


def starter6(t):
    return [
        unit("Start", t + 11.25, 0),
        unit("Straight", -t, 1),
        relays("Relay", t + 11.25, 3, 0),
        unit("Split", t + 11.25, 4),
        unit("Slide", t + 11.25, 5, 1, 90),
        unit("Rock", t + 11.25, 5, -1, 270),
    ]


EXTRA = {
    "Try3": lambda t: start(t) + [unit("K08", t, 2)],
    "Parallel7": parallel,
    "Planet7": lambda t: parallel(t, "L14"),
    "Slow5": lambda t: rod("Half", t),
    "Ellipse5": lambda t: rod("K03", t),
    "Chain5": lambda t: rod("K09", t),
    "Split5": pair,
    "TurnL": lambda t: corner(t, "Left"),
    "TurnR": lambda t: corner(t, "Right"),
    "Straight3": straight,
    "Starter6": starter6,
}


def case(k, t=0.0):
    return train(k, t) if k in DEMOS else EXTRA[k](t)


def placements():
    seen = set()
    for k in [*EXTRA, *DEMOS]:
        each = tuple(p for p, _, _ in case(k))
        if each in seen:
            continue
        seen.add(each)
        yield k, each


def starter(k, t=0.0, mode=0):
    # A one-unit bench test with every port connected, plus one control
    # on each input. For L01 use the directly meshing trammel.
    parts = fixture(k, t, mode)
    for j, port in enumerate(CATALOG[k].ports):
        inlet, axis, x, y, h = port
        if not inlet:
            if k == "L01":
                parts[j + 1] = unit("L27", -parts[0][1][2][0], 2)
            continue
        a = parts[0][1][axis][0] if k != "Relay" else t
        parts.append(unit("Start", a, 3 if axis == 2 else -2, 0, 180 if axis == 2 else 0))
    return parts


def center(items):
    lo, hi = span_bounds([p for p, _, _ in items])
    w, h = hi - lo + 1
    if w == 7 and h <= 3:
        tile = (7, 3)
    elif w > 6:
        tile = (12, 5)
    elif h > 3:
        tile = (6, 5)
    elif w <= 4:
        tile = (4, 3)
    else:
        tile = (6, 3)
    pad = (np.asarray(tile) - [w, h] + [0, 1]) // 2 - lo
    assert w <= tile[0] and h <= tile[1]

    def shift(p):
        return replace(p, x=p.x + int(pad[0]), y=p.y + int(pad[1]))

    layout = [(shift(p), q, a) for p, q, a in items]
    holes = unique_holes([p for p, _, _ in layout])
    if tile[0] == 12:
        assert all((i, j) not in holes for i in (5, 6) for j in (0, 4))
    return layout, tile
