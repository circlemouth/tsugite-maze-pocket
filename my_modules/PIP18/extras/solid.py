"""PIP18 v2 printable geometry for ten different mechanisms, mm, Z0 on the bed."""

import numpy as np
import shapely as sh
import manifold3d as man
from common import g, scad

M = man.Manifold


def solid(raw):
    v, f = raw
    return M(man.Mesh64(np.array(v, dtype="float64"), np.array(f, dtype="uint64")))


def mesh(body):
    body = body.simplify(0.000015)
    assert len(body.decompose()) == 1, (
        "disconnected body",
        body.bounding_box(),
        len(body.decompose()),
    )
    data = body.to_mesh64()
    v = np.asarray(data.vert_properties)[:, :3].copy()
    f = np.asarray(data.tri_verts).astype(np.int64)
    assert abs(v[:, 2].min()) < 0.00001, body.bounding_box()
    v[abs(v[:, 2]) < 1e-6, 2] = 0
    # Canonical order for an exported shell; leave its winding intact.
    order = np.lexsort(v.T[::-1])
    f = np.argsort(order)[f]
    f = f[np.arange(len(f))[:, None], (np.argmin(f, axis=1)[:, None] + np.arange(3)) % 3]
    return v[order], f[np.lexsort(f.T[::-1])]


def cyl(r, h, z=0, x=0, y=0, end=None, n=96):
    return M.cylinder(h, r, r if end is None else end, n).translate([x, y, z])


def box(x1, y1, x2, y2, h, z=0):
    return M.cube((x2 - x1, y2 - y1, h)).translate([x1, y1, z])


def poly(points, h, z=0):
    p = points if isinstance(points, sh.Polygon) else sh.Polygon(points)
    assert p.is_valid and p.area > 0
    p = sh.orient_polygons(p)
    loops = [np.asarray(v.coords)[:-1] for v in [p.exterior, *p.interiors]]
    return M.extrude(man.CrossSection(loops), h).translate([0, 0, z])


def radial(points, n=112):
    # Solid of revolution. Profile is (height, radius), interior is filled.
    line = [[0, points[0][0]]] + [[r, z] for z, r in points] + [[0, points[-1][0]]]
    return M.revolve(man.CrossSection(np.asarray(line, float)), n)


def cut_bore():
    points = g.bore(False)
    return radial([(-0.12, points[0][1]), *points, (12.2, points[-1][1])])


def top(start=3.4, neck=4.4, phase=0):
    """Expand upwards to the unchanged 16-tooth section, ending at Z12."""
    assert 12 - start + neck > 9.95
    teeth = g.turn(g.gear(16, 16, 18.0), phase)
    return poly(teeth, 12 - start, start) ^ cyl(neck, 12 - start, start, end=neck + 12 - start)


def link(a, b, r, h, z=0, n=72):
    return M.batch_hull([cyl(r, h, z, *p, n=n) for p in (a, b)])


def head(r=1.99, t=1.16, h=3.62):
    return radial([(0, r), (0.72, r), (1.74, t), (h, t)], 72)


def pinhole(r=1.99, t=1.16, c=0.45, height=3.65):
    return radial([(-0.15, r + c), (0.72, r + c), (1.74, t + c), (height, t + c)], 72)


def slot(x, y, s, head=2.55, core=1.55):
    # A pair of sloping edges between equal straight sections, parallel to X.
    def cap(r, h, z, end=None):
        return M.batch_hull([cyl(r, h, z, x + d, y, end, 88) for d in (-s, s)])

    return (
        cap(head + 0.46, 0.91, -0.1)
        + cap(head + 0.46, 1.2, 0.8, core + 0.46)
        + cap(core + 0.46, 2.0, 1.99)
    )


def crank(angle=90, radius=8.75):
    # Bridge from the pin towards the rising hub. Its underside rises
    # slightly faster than one layer per 0.2 mm of horizontal travel.
    pin = head().translate([radius, 0, 0])
    run = radius - 6.25
    bridge = M.batch_hull(
        [cyl(1.16, 0.09, 3.47, radius, 0, n=72), cyl(1.16, 0.14, 3.47 + 1.04 * run, 6.25, 0, n=72)]
    )
    return (pin + bridge).rotate([0, 0, angle])


def frame(work, d=0, posts=(), extra="", arm=None):
    """The v2 socket and fork are cut from the upstream OpenSCAD modules."""
    if d and not posts and not extra and arm is None:
        return solid(scad(work, f"path_frame({d},[[1,0]],true);")).translate([d / 2, 0, 0])
    left = -9
    body = "spindle(0,0,0);"
    if d:
        body += f"spindle({d},0,0);"
    for x, y in posts:
        body += f"spindle({x},{y},2);"
    body += extra
    outline = ""
    if arm:
        # Limit the extra spine to its supports. A hull between the post
        # centres keeps the socket side clear.
        for q in arm:
            pads = "".join(f"translate([{x},{y},0])cylinder(r=3.45,h=23.2,$fn=48);" for x, y in q)
            outline += f"hull(){{{pads}}}"
    if d:
        outlet = f"translate([{d},0,0])"
        cut = outlet + "clearance_cut();"
        fork = outlet + "male();"
    else:
        cut = fork = ""
    text = f"""
    $fn=64;
    intersection(){{
      union(){{ {body} }}
      difference(){{
        union(){{
          difference(){{
            union(){{
              translate([{left},-6.3,0])cube([{18 + d},12.6,23.2]);
              {outline}
            }}
            {cut}
          }}
          {fork}
        }}
        translate([-9,0,0])receiver();
      }}
    }}
    """
    return solid(scad(work, text))
