"""Five additions that change a full turn of motion relative to the core set."""

from dataclasses import dataclass
import json
import math
import numpy as np
from common import g, stock_frame, scad, shift
from advanced import crown
from extras.law import spin, IDLE


@dataclass(frozen=True)
class Variant:
    id: str
    span: float = 0.0
    teeth: tuple = ()
    ports: tuple = ()
    runs: tuple = ()
    cam: tuple = ()
    tip: float = 0.0
    index: tuple = ()
    has_input: bool = True

    @property
    def family(self):
        return self.id[0]

    @property
    def axes(self):
        return (-self.span / 2, self.span / 2) if self.span else (0.0,)

    @property
    def magnitude(self):
        return sum(map(abs, self.cam))


VARIANTS = {
    u.id: u
    for u in [
        Variant("E08", 20.15, (20, 20), ((1, 0),), runs=((4, 5), (6, 5))),
        Variant("F06", cam=(0.0, 0.67, 0.0)),
        Variant("G06", cam=(0.0, 0.67, 0.0), tip=19),
        Variant("H01", 20.15, (14, 25), ((0, 90), (1, 0))),
        Variant("I03", 18.3, index=(4, 135)),
    ]
}


def sector(runs):
    """Clip the first and last teeth of each active interval; omit the rest."""
    n = 20
    assert sum(on + off for on, off in runs) == n and all(on >= 4 and off >= 2 for on, off in runs)
    teeth = g.gear(n, n, g.D).reshape(n, 2, 9, 2)
    m, r, rb, ra, rf = g.spec(n, n, g.D)
    wanted = []
    for on, off in runs:
        wanted.extend([r - 0.13] + [ra] * (on - 2) + [r - 0.13] + [rf] * off)
    result = []
    for tooth, limit in zip(teeth, wanted):
        for sign, flank in zip((-1, 1), tooth):
            a = flank[::-sign]
            if limit == rf:
                piece = a[:1]
            elif limit == ra:
                piece = a
            else:
                lengths = np.linalg.norm(a, axis=1)
                k = np.searchsorted(lengths, limit)
                last = a[k - 1] + (a[k] - a[k - 1]) * (limit - lengths[k - 1]) / (
                    lengths[k] - lengths[k - 1]
                )
                piece = np.vstack((a[:k], last))
            result.extend(piece[::-sign])
    return np.array(result)


def intermittent(runs, t):
    """Signed output for input t; zero gap drift is assumed during dwell."""

    def travel(deg):
        cycles, u = divmod(deg, 360.0)
        result = cycles * sum(18 * n for n, _ in runs)
        for on, off in runs:
            result += min(18 * on, max(u, 0))
            u -= 18 * (on + off)
        return result

    return travel(9 - t) - travel(9)


def cam_outline(cam):
    # x = h*n + h'*t for the outward normal n. Every odd harmonic cancels
    # between opposite support lines, so the width is always 2*6.4 mm.
    assert sum((m * m - 1) * abs(c) for m, c in zip((1, 3, 5), cam)) < 6.4
    phi = np.linspace(0, math.tau, 256, endpoint=False)
    h = np.full_like(phi, 6.4)
    dh = np.zeros_like(phi)
    for order, a in zip((1, 3, 5), cam):
        h += a * np.cos(order * (phi - math.pi / 2))
        dh -= a * order * np.sin(order * (phi - math.pi / 2))
    return np.column_stack((h * np.cos(phi) - dh * np.sin(phi), h * np.sin(phi) + dh * np.cos(phi)))


def slide(cam, t):
    return sum(c * np.cos(np.deg2rad(t) * n) for n, c in zip((1, 3, 5), cam))


def swing(cam, t):
    # Cam centre is 14 mm from the pivot. Solve for zero lateral offset
    # between the rotating slot and the two support lines of the cam.
    a, b, c = cam
    theta = np.deg2rad(t)
    u = np.zeros_like(theta)
    for _ in range(6):
        q = u - theta
        residual = 14 * np.sin(u) + a * np.sin(q) - b * np.sin(3 * q) + c * np.sin(5 * q)
        deriv = 14 * np.cos(u) + a * np.cos(q) - 3 * b * np.cos(3 * q) + 5 * c * np.cos(5 * q)
        u -= residual / deriv
    return np.rad2deg(u)


def cam_parts(u, work):
    rocking = u.family == "G"
    offset = 0 if rocking else float(slide(u.cam, 0))
    e = sum(abs(c) * n for n, c in zip((1, 3, 5), u.cam))
    # Slot length includes the derivative of the support function. Axial
    # guides only need to cover the displacement, not that derivative.
    yoke = scad(work, f"follower({str(rocking).lower()},{e},{offset},{u.tip},{u.magnitude});")
    curve = cam_outline(u.cam)
    wheel = crown([(0, curve), (3.6, curve)], 3.9, 3.6, g.bore(False))
    return [stock_frame(work, "Rock" if rocking else "Slide"), wheel, yoke]


def index_angle(index, t):
    n, interval = index
    half = 180 / n
    bound = 90 - half

    def single(a):
        k, u = divmod(a + 180, 360)
        u -= 180
        if abs(u) < bound:
            phi = math.radians(u)
            y = math.degrees(math.atan2(-math.sin(phi), 1 / math.sin(math.pi / n) - math.cos(phi)))
            return y - half - 2 * k * half
        return -(k + (u >= bound)) * 2 * half

    return sum(
        single(t + a) - single(a) for a in ([90] if interval == 360 else [90, 90 + interval])
    )


def indexer(u, work):
    n, interval = u.index
    pin = u.span * math.sin(math.pi / n)
    c = dict(n=n, p=pin, angles=[90, 90 + interval], core=4.10, lock=7.96, r=13.76, cut=58)
    slim = False
    frame = scad(work, f"index_frame({u.span},{json.dumps(slim)});")
    bore = g.bore(slim)
    opening = [(-0.1, 0), (-0.1, bore[0][1]), *bore, (12.12, bore[-1][1]), (12.12, 0)]
    hole = json.dumps([[radius, z] for z, radius in opening])
    teeth = json.dumps(g.gear(g.N, g.N, g.A).tolist())
    call = "index_driver({p},{angles},{lock},{core},{cut},".format(**c) + teeth + "," + hole + ");"
    driver = scad(work, call)
    wheel = scad(work, ("index_wheel(" + str(u.span) + ",{n},{p},{r},{lock});").format(**c))
    return [frame, shift(driver, u.axes[0]), shift(wheel, u.axes[1])]


def build(u, work):
    if u.index:
        return indexer(u, work)
    if u.cam:
        return cam_parts(u, work)
    frame = scad(work, f"path_frame({u.span},{json.dumps(u.ports)},true);")
    n, b = u.teeth
    if u.runs:
        edge = sector(u.runs)
        driver = crown([(0, edge), (3.4, edge)], 3.75, 3.4, g.bore(False))
    else:
        driver = g.rotor(lower=(n, b, 0))
    driven = g.rotor(lower=(b, n, 0), baseangle=180 + 180 / b)
    return [frame, shift(driver, u.axes[0]), shift(driven, u.axes[1])]


def poses(u, t):
    q = [IDLE, spin(t, (u.axes[0], 0.0))]
    if u.family == "F":
        return q + [(0.0, 0.0, slide(u.cam, t) - slide(u.cam, 0), 0.0)]
    if u.family == "G":
        return q + [spin(swing(u.cam, t), (0, -14))]
    if u.index:
        a = index_angle(u.index, t)
    elif u.runs:
        a = intermittent(u.runs, t)
    else:
        a = -t * u.teeth[0] / u.teeth[1]
    return q + [spin(a, (u.axes[1], 0.0))]


def with_relays(u, adj, t):
    states = poses(u, t)
    for _, x, y, theta, i in adj:
        states.extend([(theta, x, y, 0.0), (theta + 11.25 - states[i + 1][0], x, y, 0.0)])
    return states
