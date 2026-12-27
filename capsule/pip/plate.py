"""Deterministic 3MF plates of print-in-place STL units. Needs NumPy and VTK.

Each source file is one mesh object. Its disconnected shells remain in their
original coordinates. A repeated source adds a build instance, not a new mesh.
No printer, slicing or filament commands are embedded.
"""
from io import BytesIO
from itertools import combinations
from pathlib import Path
from xml.etree import ElementTree as ET
from xml.sax.saxutils import quoteattr
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

import numpy as np
from vtkmodules.util.numpy_support import vtk_to_numpy
from vtkmodules.vtkIOGeometry import vtkSTLReader

BED = 256.0
GAP = 5.0
CORE = 'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
MODEL = '3D/3dmodel.model'
TYPES = ('<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
         '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
         '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
         '</Types>')
RELS = ('<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="r0" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
        '</Relationships>')


def _read(path):
    reader = vtkSTLReader()
    reader.SetFileName(str(path))
    reader.MergingOn()  # Index coincident STL corners, preserving all shell positions.
    reader.Update()
    data = reader.GetOutput()
    if not data.GetNumberOfPolys():
        raise ValueError(f'{path}: empty or unreadable mesh')
    v = vtk_to_numpy(data.GetPoints().GetData()).copy()
    f = vtk_to_numpy(data.GetPolys().GetData()).reshape(-1, 4)[:, 1:].astype(np.int64)
    if not np.isfinite(v).all() or abs(float(v[:, 2].min())) > 1e-5:
        raise ValueError(f'{path}: expected finite coordinates and base Z=0')
    if np.ptp(v, axis=0).min() <= 0:
        raise ValueError(f'{path}: zero extent')
    if f.min() < 0 or f.max() >= len(v):
        raise ValueError(f'{path}: invalid indices')
    # Closed, consistently wound shells must have each edge once per direction.
    i = f.ravel()
    j = np.roll(f, -1, axis=1).ravel()
    edge = np.sort(i * len(v) + j)
    if np.any(i == j) or np.any(np.diff(edge) == 0) or not np.array_equal(edge, np.sort(j * len(v) + i)):
        raise ValueError(f'{path}: open, duplicated or inconsistently wound edges')
    tri = v[f].astype(np.float64)
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    if np.any(np.all(normal == 0, axis=1)):
        raise ValueError(f'{path}: degenerate face')
    return v, f


def _positions(ids, meshes):
    cols = {1: 1, 2: 2, 3: 3, 4: 2, 6: 3, 9: 3}.get(len(ids))
    if not cols:
        raise ValueError('use 1, 2, 3, 4, 6 or 9 units')
    lo = np.array([meshes[i][0].min(axis=0)[:2] for i in ids], dtype=float)
    hi = np.array([meshes[i][0].max(axis=0)[:2] for i in ids], dtype=float)
    # Align tile centres, then translate the bounding box of the entire group.
    pitch = (hi - lo).max(axis=0) + GAP
    grid = np.array([(i % cols, -(i // cols)) for i in range(len(ids))]) * pitch
    moves = grid - (hi + lo) / 2
    moves += (BED - (lo + moves).min(axis=0) - (hi + moves).max(axis=0)) / 2
    return moves


def _object(i, name, v, f):
    # Nine significant decimal digits round-trip the STL reader's float32 vertices.
    vertices = ''.join('<vertex x="%.9g" y="%.9g" z="%.9g"/>' % tuple(p) for p in v)
    faces = ''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(t) for t in f)
    return (f'<object id="{i}" name={quoteattr(name)} type="model"><mesh>'
            f'<vertices>{vertices}</vertices><triangles>{faces}</triangles></mesh></object>')


def _verify(blob, ids, meshes):
    with ZipFile(BytesIO(blob)) as archive:
        if archive.testzip() is not None or set(archive.namelist()) != {'[Content_Types].xml', '_rels/.rels', MODEL}:
            raise ValueError('broken 3MF package')
        ET.fromstring(archive.read('[Content_Types].xml'))
        rels = ET.fromstring(archive.read('_rels/.rels'))
        if rels[0].get('Target') != '/' + MODEL:
            raise ValueError('wrong model target')
        model = ET.fromstring(archive.read(MODEL))
    if model.tag != '{' + CORE + '}model' or model.get('unit') != 'millimeter':
        raise ValueError('wrong units or namespace')
    resources, build = model
    if len(resources) != len(meshes) or len(build) != len(ids):
        raise ValueError('unexpected object count')
    for obj, i in zip(resources, meshes):
        if obj.get('id') != str(i):
            raise ValueError('object ID mismatch')
        verts, faces = obj[0]
        v = np.array([(p.get('x'), p.get('y'), p.get('z')) for p in verts], dtype=np.float32)
        f = np.array([(t.get('v1'), t.get('v2'), t.get('v3')) for t in faces], dtype=np.int64)
        if not np.array_equal(v, meshes[i][0]) or not np.array_equal(f, meshes[i][1]):
            raise ValueError('mesh changed during 3MF export')
    boxes = []
    for item, i in zip(build, ids):
        t = np.fromstring(item.get('transform'), sep=' ')
        if (item.get('objectid') != str(i) or len(t) != 12 or t[-1] != 0 or
                not np.array_equal(t[:9], np.eye(3).ravel())):
            raise ValueError('unexpected build transform')
        vertices = meshes[i][0][:, :2] + t[9:11]
        boxes.append((vertices.min(axis=0), vertices.max(axis=0)))
    lo = np.min([a for a, b in boxes], axis=0)
    hi = np.max([b for a, b in boxes], axis=0)
    if lo.min() < GAP or hi.max() > BED - GAP or np.max(abs(hi + lo - BED)) > 1e-5:
        raise ValueError('plate not centred or exceeds printable area')
    for (a, b), (c, d) in combinations(boxes, 2):
        if max((c - b).max(), (a - d).max()) < GAP - 1e-5:
            raise ValueError('insufficient spacing')


def make(path, files):
    """Write a centred and verified 3MF. All STL inputs must already be bed oriented."""
    names = [Path(p).resolve(strict=True) for p in files]
    refs = {p: i for i, p in enumerate(dict.fromkeys(names), 1)}
    ids = [refs[p] for p in names]
    meshes = {i: _read(p) for p, i in refs.items()}
    positions = _positions(ids, meshes)
    objects = ''.join(_object(i, p.stem, *meshes[i]) for p, i in refs.items())
    items = ''.join(f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x:.8f} {y:.8f} 0"/>'
                    for i, (x, y) in zip(ids, positions))
    model = (f'<model unit="millimeter" xml:lang="ja-JP" xmlns="{CORE}">'
             f'<resources>{objects}</resources><build>{items}</build></model>')
    buf = BytesIO()
    with ZipFile(buf, 'w') as archive:
        for name, text in [('[Content_Types].xml', TYPES), ('_rels/.rels', RELS), (MODEL, model)]:
            info = ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            info.create_system = 3
            info.external_attr = 0o100644 << 16
            archive.writestr(info, text.encode('utf-8'), compress_type=ZIP_DEFLATED, compresslevel=8)
    blob = buf.getvalue()
    _verify(blob, ids, meshes)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(blob)


if __name__ == '__main__':
    import argparse
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('output', type=Path)
    cli.add_argument('stl', type=Path, nargs='+')
    args = cli.parse_args()
    make(args.output, args.stl)
