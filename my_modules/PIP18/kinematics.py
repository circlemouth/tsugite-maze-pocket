"""Triangle sections and in/out gear profiles from the v2 reference."""

import ctypes as ct
import shapely as sh
from common import g
import layers

_aswkb = layers.bind("GEOSGeomToWKB_buf", ct.c_void_p, ct.c_void_p, ct.POINTER(ct.c_size_t))
_release = layers.bind("GEOSFree", None, ct.c_void_p)


def section(block, z):
    p = layers.section(block, z)
    if p is None:
        return sh.Polygon()
    size = ct.c_size_t()
    ptr = _aswkb(p, ct.byref(size))
    if not ptr:
        layers.destroy(p)
        raise RuntimeError("GEOS WKB export failed")
    try:
        return sh.from_wkb(ct.string_at(ptr, size.value)).simplify(0.000003)
    finally:
        _release(ptr)
        layers.destroy(p)


def check_ports(u, blocks):
    for i, x in enumerate(u.axes):
        if i and u.index:
            continue
        expected = sh.Polygon(
            g.turn(g.gear(16, 16, 18), 11.25 if i and u.span == 18 else 0) + [x, 0]
        )
        face = section(blocks[i + 1], 11.9)
        assert face.geom_type == "Polygon" and len(face.interiors) == 1, (u.id, "port", i)
        err = face.exterior.hausdorff_distance(expected.exterior)
        assert err < 0.001, (u.id, "port geometry", i, err)
