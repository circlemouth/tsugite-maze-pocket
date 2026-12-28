"""Static layer, capture, snap fit and conservative full-motion capsule checks."""

from types import SimpleNamespace
from math import radians
import numpy as np
import shapely as sh
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
from common import read_mesh, g, RULES
from screen import check_plate, fit as fit_variant
from variants import VARIANTS
from kinematics import section, check_ports
from joints import joint_gap, shaft_check, neighbors
from registry import path
from extras.law import SHELLS, SPAN
from extras.planar import BAR_R, ORBIT_R
from extras.axial import ECC, CRANK_R
from extras.chain import STEP, SLEEVE
import layers


def fit(key, parts):
    """Centre restricted to (x,0,z). Store farthest radial extremes around each axis."""
    fixed = parts[0][0]
    points = [fixed]
    if key == "K05":
        points.append(fixed[(fixed[:, 2] < 3.2) & (fixed[:, 1] > 9)] + [0, 1.40, 0])

    def disc(x, radius, z):
        r = np.broadcast_to(radius, np.shape(z))
        for sign in (-1, 1):
            points.append(np.column_stack((x + sign * r, np.zeros_like(r), z)))

    axes = [0.0, SPAN[key]] if key in SPAN else [0.0]
    for j, (xyz, _) in enumerate(parts[1:], 1):
        if j <= len(axes):
            x = axes[j - 1]
            disc(x, np.linalg.norm(xyz[:, :2] - [x, 0], axis=1), xyz[:, 2])
        elif key == "K01":
            # Extra travel to either slot end, including clearance.
            points.extend([xyz + [dx, 0, 0] for dx in (-2.80, 2.80)])
        elif key == "K02":
            # Bar is a straight link with circular ends on two equal throws.
            for x in axes:
                disc(x, BAR_R + 3.71, [0.0, 3.01])
        elif key == "K04":
            points.extend([xyz + [0, 0, dz] for dz in (-0.65, 3.30)])
        elif key in ("K06", "K07", "K10"):
            d = ECC if key == "K06" else ORBIT_R if key == "K10" else 0.0
            c = g.turn(np.array([d, 0]), 90 + (j - 2) * 120 if key == "K10" else 0)
            disc(0, d + np.linalg.norm(xyz[:, :2] - c, axis=1), xyz[:, 2])
        elif key == "K08":
            # Connecting rod is contained in the convex hull of its ends.
            # The shoe and rail move only along X.
            if j == 2:
                for x, r in [(0, CRANK_R + 8.46), (15.65, 3.11), (20.15, 3.11)]:
                    disc(x, r, [0.0, 3.06])
            else:
                points.extend([xyz, xyz + [-2 * CRANK_R, 0, 0]])
        else:
            assert key == "K09"
            # Centres on pitch circles or on chords between corresponding
            # centres. Each complete link lies within the inflated hull.
            if j == 3:
                for x in axes:
                    disc(x, STEP + SLEEVE + 0.01, [0.0, 6.87])
    v = np.concatenate(points)
    v = v[ConvexHull(v).vertices]

    def measure(q):
        x, z = q
        r2 = (v[:, 0] - x) ** 2 + v[:, 1] ** 2
        return 2 * np.sqrt([(r2 + (v[:, 2] - z) ** 2).max(), r2.max()])

    cap = RULES["capsule"]
    limits = (
        np.array([cap["estimated_inner_sphere"], cap["estimated_clear_opening"]])
        - 2 * cap["margin_per_side"]
    )
    initial = axes[-1] / 2
    sol = minimize(
        lambda q: max(measure(q) / limits),
        [initial, 11.0],
        method="Nelder-Mead",
        options={"initial_simplex": [[initial, 11], [initial + 2, 11], [initial, 12]]},
    )
    center = sol.x.round(4)
    diam = measure(center)
    assert (diam <= limits).all(), (key, diam)
    return dict(cx=center[0], cz=center[1], ball_mm=round(diam[0], 5), opening_mm=round(diam[1], 5))


def raw_minimum(file, audit):
    """The v2 audit rounds the winning gap after choosing its layer and pair.
    Measure that pair again with the same GEOS sections before accepting it.
    """
    shown, z, i, j = audit["min_xy_gap_z_pair"]
    blocks = layers.shells(str(file))
    contours = []
    try:
        for idx in (i, j):
            contours.append(layers.geom(layers.section(blocks[idx], z)))
        raw = layers.scalar(layers.distance_, *contours)
        assert round(raw, 5) == shown
        return raw
    finally:
        for contour in contours:
            layers.destroy(contour)


def geometry(key, root):
    file = path(root, key)
    check_plate(key, [file], root / "3MF" / (key + ".3mf"))
    a = layers.audit(file)
    p = read_mesh(file)
    assert len(p) == a["shells"] == len(a["bed_shell_islandcount_area"]) == SHELLS.get(key, 3), key
    assert not (a["floating_z_shell_area"] or a["unseen_shells"] or a["touch_z_pair_area"]), key
    for v, f in p:
        assert v[:, 2].min() == 0.0, key
        b, c, d = v[f].transpose(1, 0, 2)
        assert np.einsum("ij,ij->", b, np.cross(c, d)) > 0, key
    gap = raw_minimum(file, a)
    a["raw_min_xy_mm"] = gap
    peak = max((v[-1] for v in a["beyond_reach_z_shell_area"]), default=0.0)
    assert gap >= RULES["quality"]["min_print_xy"] and peak < 0.04, (key, gap, peak)
    shape = fit_variant(VARIANTS[key], p) if key in VARIANTS else fit(key, p)
    dims = np.ptp(np.concatenate([v for v, f in p]), axis=0).round(4)
    row = dict(
        id=key,
        shells=len(p),
        layers=a["layers"],
        x_mm=dims[0],
        y_mm=dims[1],
        z_mm=dims[2],
        min_xy_mm=round(gap, 5),
        peak_excess_mm2=peak,
        floating=0,
        touch=0,
        **shape,
    )
    return row, a


def free_radius(key, z):
    """Largest possible excursion toward a Relay of bodies other than the ports."""
    if key == "K01" and z < 3.15:
        # Translation is horizontal. The rack stays at least 6.4 off centre.
        return 18 - np.hypot(18 - 12.45 - 2.8, 6.4)
    if key == "K02" and z < 3.01:
        return BAR_R + 3.71
    if key == "K04" and z < 8.01:
        return 9.33
    if key == "K06" and z < 3.05:
        return ECC + 11.25
    if key == "K07" and z < 3.01:
        return 14.64
    if key == "K08" and z < 3.21:
        return CRANK_R + 8.46
    if key == "K09" and z < 6.87:
        return STEP + (SLEEVE if z < 2.17 else 0.95)
    if key == "K10" and z < 3.03:
        return ORBIT_R + 4.97
    return 0.0


def clearance(u, blocks, relay):
    gear = sh.Polygon(g.gear(16, 16, 18)).buffer(0.03)
    worst = 1e6

    def radius(p, x=0):
        coords = sh.get_coordinates(p)
        return np.linalg.norm(coords - [x, 0], axis=1).max(initial=0)

    for z in np.arange(0.1, 12, 0.2):
        rotor = section(relay[1], z)
        rr = radius(rotor)
        rpost = radius(section(relay[0], z))
        frame = section(blocks[0], z)
        for label, x, y, ang, i in neighbors(u):
            cx = u.axes[i]
            worst = min(
                worst,
                frame.distance(sh.Point(x, y)) - rr,
                18 - free_radius(u.id, z) - max(rr, rpost),
            )
            for j, ax in enumerate(u.axes):
                p = section(blocks[j + 1], z)
                r = radius(p, ax)
                dist = abs(x - ax)
                worst = min(worst, dist - r - rpost)
                if i != j:
                    worst = min(worst, dist - r - rr)
                else:
                    other = sh.transform(p, lambda xy: xy - [cx, 0]).difference(gear)
                    worst = min(
                        worst, 18 - radius(other) - rr, 18 - r - radius(rotor.difference(gear))
                    )
    assert worst > 0.3, (u.id, worst)
    return round(worst, 5)


def joints(key, root):
    d = SPAN.get(key, 0)
    u = SimpleNamespace(
        id=key,
        span=d,
        index=None,
        cam=None,
        axes=(0, d) if d else (0,),
        family="K",
        has_input=True,
        ports=((1, 0),) if d else (),
    )
    u = VARIANTS.get(key, u)
    blocks = layers.shells(str(path(root, key)))
    relay = layers.shells(str(path(root, "Relay")))
    check_ports(u, blocks)
    rows = joint_gap(blocks, u, relay)
    margin = clearance(u, blocks, relay) if key in SHELLS else ""
    cap = shaft_check(u, blocks)
    for row in rows:
        row.update(nonmesh_gap_mm=margin, shaft_overlap_mm=cap)
    return rows


def interface():
    shape = g.gear(16, 16, 18)
    low = min(
        sh.Polygon(g.turn(shape, t)).distance(sh.Polygon(g.turn(shape, 11.25 - t) + [18, 0]))
        for t in np.arange(0, 22.5, 0.025)
    )
    bound = low - 2 * 0.03 - 2 * 9.90 * radians(0.0125)
    assert bound > 0.3
    return round(low, 6), round(bound, 6)
