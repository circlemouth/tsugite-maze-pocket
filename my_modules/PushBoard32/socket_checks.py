"""Rigid 3-D witness tests on exported peg/board meshes, not a spring simulation."""

from functools import lru_cache
import numpy as np
from extras.solid import M, solid
from verify_motion import get
from dock import SEAT


def latch_travel(distance, misalignment=0.0):
    # Section through the flexure centre. Evaluate all slope changes rather
    # than testing only the point of peak interference in the nominal fit.
    z = [0.0, 2.15, 3.60, 4.0] + [
        float(np.clip(v - distance, 0.0, 4.0)) for v in (3.88, 4.63, 4.82, 6.19, 8.75, 11.38, 11.40)
    ]
    lip = np.interp(z, [0.0, 2.15, 3.6, 4.0], [8.96, 8.96, 8.20, 8.20])
    key_z = np.array(z) + distance
    head = np.interp(
        key_z,
        [0.0, 3.88, 4.63, 4.82, 6.19, 8.75, 11.38, 11.4, 11.401],
        [7.97, 7.97, 8.56, 8.56, 7.96, 7.96, 6.0, 6.0, 0.0],
    )
    shank = np.interp(key_z, [0.0, 8.75, 11.38, 11.4, 11.401], [8.0, 8.0, 6.0, 6.0, 0.0])
    return float(np.maximum(0.0, np.maximum(head, shank) + misalignment - lip).max())


def required_flex():
    travel = np.linspace(0.0, 11.4, 571)
    vals = np.array([[latch_travel(d, x) for x in (-0.2, 0.0, 0.2)] for d in travel])
    assert vals[0, 1] < 1e-8 and vals[0, 2] < 0.065 and np.allclose(vals.max(0), [0.16, 0.36, 0.56])
    return vals


@lru_cache(None)
def reference(folder):
    # Compare only the bearing surface. Exclude the engraved floor in the bore.
    clip = M.cube((19.0, 19.0, 11.42)).translate([-9.5, -9.5, 0])
    core = M.cube((8.5, 8.5, 3.0)).translate([-4.25, -4.25, 0])
    peg = solid(get(folder, "Start")[0]).translate([0, 0, -SEAT])
    return clip - core, peg ^ (clip - core)


def same_post(folder, housing, x, y, z):
    clip, nominal = reference(folder)
    actual = housing.translate([-x, -y, -z]) ^ clip
    diff = (actual - nominal).volume() + (nominal - actual).volume()
    assert abs(diff) < 0.002, (x, y, diff)


def witnesses(folder):
    _, post = reference(folder)
    crop = M.cube((18.0, 18.0, 4.02)).translate([-9.0, -9.0, -0.01])
    plate = solid(get(folder, "Grid11")[0]) ^ crop
    # Contact must be restricted to the four independent spring tips.
    # Axis-aligned bias, not simultaneous per-axis tolerances.
    for x, y in [(0, 0), (0.2, 0), (-0.2, 0), (0, 0.2), (0, -0.2)]:
        for z in [0.0, 0.15, 0.4, 0.8, 1.0, 1.2, 1.7, 2.2, 2.8, 4.0, 8.0, 11.4]:
            touch = post.translate([x, y, -z]) ^ plate
            depths = np.zeros(4)
            residual = 0.0
            for chunk in touch.decompose():
                volume = chunk.volume()
                if volume < 1.0e-5:
                    residual += abs(volume)
                    continue
                xa, ya, za, xb, yb, zb = chunk.bounding_box()
                assert za > 2.1 and zb <= 4.00001, (x, y, z, chunk.bounding_box())
                if max(abs(xa), abs(xb)) < 1.6:
                    i = 1 if ya > 0 else 3
                else:
                    assert max(abs(ya), abs(yb)) < 1.6
                    i = 0 if xa > 0 else 2
                depths[i] = max(depths[i], (xb, yb, -xa, -ya)[i] - 8.2)
            assert residual < 0.0001
            if z == 1.0:
                assert np.allclose(depths, [latch_travel(z, a) for a in (x, y, -x, -y)], atol=1e-4)
                assert np.all(depths >= 0.1599)
            if z == 0.0:
                assert depths.max() < (0.065 if x or y else 1e-5)
            if z >= 2.8:
                assert not depths.any(), (x, y, z, depths)
            yield [x, y, z, *np.round(depths, 5)]
