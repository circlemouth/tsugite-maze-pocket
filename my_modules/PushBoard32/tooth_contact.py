"""Check engagement on the exported triangles, independent of ideal tooth outlines.

Lock one shaft and rotate the other about its own axle by six degrees in
either direction. Neither perturbed pose should be possible without motion
at the neighbour. These are deliberate interference tests, not load tests.
"""

import numpy as np
import fcl
from combinations.spatial import zmat
from verify_motion import clash
from engagement import ports, graph


def contacts(rig, rows):
    centres = {ref: np.r_[xy, 0.0] for ref, xy, n, angle in ports(rows)}
    for a, b in graph(rows):
        first, other = a[:2], b[:2]
        shape = rig.objects[first]
        r, d = rig.transforms[first]
        centre = centres[a]
        assert not clash(shape, rig.objects[other]), (a, b)
        try:
            for angle in [-6.0, 6.0]:
                turn = zmat(angle)
                shape.setTransform(fcl.Transform(turn @ r, centre + turn @ (d - centre)))
                assert clash(shape, rig.objects[other]), (a, b, angle)
        finally:
            shape.setTransform(fcl.Transform(r, d))
        yield a, b
