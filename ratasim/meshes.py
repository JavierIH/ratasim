"""What the robots' meshes are made with (each one's cad.py, pcb.py or model.py): STL and OBJ files, a board from its
outline, a polygon in triangles, and the parts of a STEP model tessellated with gmsh. Triangles are arrays (n, 3, 3),
counter-clockwise seen from outside; everything is in mm.
"""
import os
import struct
from contextlib import contextmanager

import numpy as np

from .made import whole

_STL = np.dtype([('normal', '<f4', 3), ('corners', '<f4', 9), ('attribute', '<u2')])


def doubled_areas(tris):
    """Each triangle's normal, as long as twice its area."""
    return np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])


# ---- files -------------------------------------------------------------------------------------------------------
def read_stl(path):
    """An STL file's triangles, binary or ASCII; its degenerate ones dropped."""
    with open(path, 'rb') as f:
        data = f.read()
    n = struct.unpack('<I', data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:
        t = np.frombuffer(data[84:], _STL)['corners'].reshape(-1, 3, 3).astype(np.float64)
    else:
        lines = (line.split() for line in data.decode(errors='replace').splitlines())
        t = np.array([w[1:4] for w in lines if w and w[0] == 'vertex'], np.float64).reshape(-1, 3, 3)
    return t[np.linalg.norm(doubled_areas(t), axis=1) > 1e-6]


def write_stl(path, tris):
    """A binary STL file, its normals left out (MuJoCo works them out)."""
    tris = np.asarray(tris, np.float32).reshape(-1, 9)
    rec = np.zeros(len(tris), _STL)
    rec['corners'] = tris
    with whole(path) as f:
        f.write(b'\0' * 80 + struct.pack('<I', len(tris)) + rec.tobytes())


def write_obj(path, tris, crease=35):
    """An OBJ file, each corner's normal the mean of its vertex's faces within the crease angle (deg) of its own face,
    weighted by their areas: smooth where the part is, sharp at its edges; its degenerate triangles dropped."""
    tris = np.asarray(tris, np.float64)
    tris = tris[np.linalg.norm(doubled_areas(tris), axis=1) > 1e-6]
    v, idx = np.unique(tris.reshape(-1, 3).round(4), axis=0, return_inverse=True)
    idx = idx.reshape(-1, 3)
    fn = doubled_areas(tris)
    unit = fn / np.linalg.norm(fn, axis=1, keepdims=True)
    cos = np.cos(np.radians(crease))
    corners = idx.ravel()
    face = np.repeat(np.arange(len(idx)), 3)
    order = np.argsort(corners, kind='stable')
    starts = np.searchsorted(corners[order], np.arange(len(v) + 1))
    normals = np.empty((len(corners), 3))
    for k in range(len(v)):
        cs = order[starts[k]:starts[k + 1]]
        fs = face[cs]
        near = unit[fs] @ unit[fs].T >= cos                             # (its corners, its faces)
        n = near @ fn[fs]
        normals[cs] = n / np.linalg.norm(n, axis=1, keepdims=True)
    with whole(path, 'w') as f:
        f.writelines(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in v)
        f.writelines(f'vn {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in normals)
        f.writelines(f'f {a + 1}//{3 * i + 1} {b + 1}//{3 * i + 2} {c + 1}//{3 * i + 3}\n'
                     for i, (a, b, c) in enumerate(idx))


def write_faces(path, points, faces, uvs=None):
    """An OBJ file from its points, its faces (triples of the points' indices) and, for a texture, each point's (u, v)."""
    with whole(path, 'w') as f:
        f.writelines(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in points)
        if uvs is not None:
            f.writelines(f'vt {u:.5f} {v:.5f}\n' for u, v in uvs)
        corner = '{0}/{0}' if uvs is not None else '{0}'
        f.writelines(f'f {" ".join(corner.format(i + 1) for i in face)}\n' for face in faces)


# ---- boards ------------------------------------------------------------------------------------------------------
def triangulate(poly):
    """A simple polygon (counter-clockwise) in triangles, by ear clipping: its points' indices."""
    p = [(float(x), float(y)) for x, y in poly]

    def area(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    idx, tris = list(range(len(p))), []
    while len(idx) > 3:
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = p[i0], p[i1], p[i2]
            if area(a, b, c) <= 1e-9 or any(area(a, b, p[j]) >= 0 and area(b, c, p[j]) >= 0 and area(c, a, p[j]) >= 0
                                            for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            break
        else:       # no ear: a repeated point, or one on the line between its neighbours, out
            flat = [k for k in range(len(idx)) if abs(area(p[idx[k - 1]], p[idx[k]], p[idx[(k + 1) % len(idx)]])) <= 1e-9]
            if not flat:
                raise ValueError('no ear: the outline is not simple')
            idx.pop(flat[0])
    return tris + [tuple(idx)]


def write_board(prefix, outline, top, bottom, uv):
    """A board from its outline (x, y; counter-clockwise), its faces at the heights top and bottom: PREFIXtop.obj and
    PREFIXbottom.obj, their textures' coordinates by uv(x, y, face), and PREFIXside.obj."""
    tris = triangulate(outline)
    for face, z in (('top', top), ('bottom', bottom)):
        write_faces(f'{prefix}{face}.obj', [(x, y, z) for x, y in outline],
                    tris if face == 'top' else [t[::-1] for t in tris], [uv(x, y, face) for x, y in outline])
    n = 2 * len(outline)
    write_faces(f'{prefix}side.obj', [(x, y, z) for x, y in outline for z in (top, bottom)],
                [t for i in range(0, n, 2) for t in ((i, i + 1, (i + 3) % n), (i, (i + 3) % n, (i + 2) % n))])


def write_flat_faces(prefix, tris, uv):
    """A plate's or a board's top and bottom, cut out of its triangles: PREFIXtop.obj and PREFIXbottom.obj, their
    textures' coordinates by uv(their points); the rest of its triangles (its edges, its holes' walls) returned."""
    n = doubled_areas(tris)
    up = n[:, 2] / np.linalg.norm(n, axis=1)
    z0, z1 = tris[..., 2].min(), tris[..., 2].max()
    faces = {'top': (up > 0.99) & (np.abs(tris[..., 2] - z1).max(1) < 0.01),
             'bottom': (up < -0.99) & (np.abs(tris[..., 2] - z0).max(1) < 0.01)}
    for face, m in faces.items():
        points, idx = np.unique(tris[m].reshape(-1, 3).round(4), axis=0, return_inverse=True)
        write_faces(f'{prefix}{face}.obj', points, idx.reshape(-1, 3), uv(points))
    return tris[~(faces['top'] | faces['bottom'])]


# ---- gmsh --------------------------------------------------------------------------------------------------------
@contextmanager
def gmsh_model(step=None):
    """gmsh with an empty model, or a STEP file's; closed at the end of the block."""
    try:
        import gmsh
    except ImportError:
        raise SystemExit("gmsh is needed to make this robot's meshes from its 3D model: pip install -e .[cad]")
    gmsh.initialize()
    try:
        gmsh.option.setNumber('General.Terminal', 0)
        if step:
            gmsh.option.setString('Geometry.OCCTargetUnit', 'MM')
            gmsh.option.setNumber('Geometry.OCCImportLabels', 1)
            gmsh.model.occ.importShapes(step)
        yield gmsh
    finally:
        gmsh.finalize()


def tessellate(gmsh, size, per_turn, volumes=None):
    """The surfaces of a gmsh model's volumes (all of them, or these: [(3, tag)]) in triangles size[0] to size[1] mm
    long, per_turn of them round a circle: its points (n, 3), and by volume (its tag, [(a surface's tag, its triangles
    as the points' indices)]), facing outward."""
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber('Mesh.MeshSizeMin', size[0])
    gmsh.option.setNumber('Mesh.MeshSizeMax', size[1])
    gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', per_turn)
    gmsh.model.mesh.generate(2)
    tags, points, _ = gmsh.model.mesh.getNodes()
    index = np.zeros(int(tags.max()) + 1, int)
    index[tags.astype(int)] = np.arange(len(tags))
    points = points.reshape(-1, 3)
    parts = []
    for d, volume in volumes or gmsh.model.getEntities(3):
        surfaces, faces = [], []
        for _, s in gmsh.model.getBoundary([(d, volume)], oriented=False):
            for kind, nodes in zip(*gmsh.model.mesh.getElements(2, abs(s))[::2]):
                if kind == 2:       # triangles
                    surfaces.append(abs(s))
                    faces.append(index[nodes.astype(int).reshape(-1, 3)])
        parts.append((volume, list(zip(surfaces, outward(faces, points)))))
    return points, parts


def outward(faces, points):
    """Each face's triangles (their points' indices; consistent within a face, not across faces), flipped so that
    neighbouring faces run their shared edges in opposite directions and each connected piece encloses a positive
    volume: the renderer hides triangles seen from behind."""
    links = {}      # face: [(neighbour, same direction on their shared edge)]
    edges = {}      # undirected border edge: [(face, direction)]
    for i, f in enumerate(faces):
        e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
        key = np.sort(e, axis=1)
        _, inv, count = np.unique(key, axis=0, return_inverse=True, return_counts=True)
        for k in np.flatnonzero(count[inv.ravel()] == 1):     # the face's border
            edges.setdefault(tuple(key[k]), []).append((i, bool(e[k, 0] < e[k, 1])))
    for pairs in edges.values():
        for (a, da), (b, db) in zip(pairs, pairs[1:]):
            links.setdefault(a, []).append((b, da == db))
            links.setdefault(b, []).append((a, da == db))
    flip, out = [None] * len(faces), [None] * len(faces)
    for start in range(len(faces)):
        if flip[start] is not None:
            continue
        flip[start], todo, piece = False, [start], [start]
        while todo:
            a = todo.pop()
            for b, same in links.get(a, ()):
                if flip[b] is None:
                    flip[b] = flip[a] ^ same
                    todo.append(b)
                    piece.append(b)
        tris = {i: faces[i][:, ::-1] if flip[i] else faces[i] for i in piece}
        vol = sum(np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() for t in (points[f] for f in tris.values()))
        for i, f in tris.items():
            out[i] = f[:, ::-1] if vol < 0 else f
    return out


def solid(gmsh, size, per_turn, volumes=None):
    """tessellate()'s triangles, all of them together."""
    points, parts = tessellate(gmsh, size, per_turn, volumes)
    return np.concatenate([points[f] for _, faces in parts for _, f in faces])


def step_parts(step, size=(0.15, 3.0), per_turn=10):
    """A STEP model's volumes: [(name, (r, g, b), triangles in its frame)]."""
    with gmsh_model(step) as gmsh:
        points, parts = tessellate(gmsh, size, per_turn)
        return [(gmsh.model.getEntityName(3, v), tuple(gmsh.model.getColor(3, v)[:3]),
                 np.concatenate([points[f] for _, f in faces])) for v, faces in parts if faces]


def merged(groups, out):
    """An STL file in out for each {(body, (r, g, b)): [(a part's name, its triangles)]}: their entries for its
    manifest."""
    entries = []
    for i, ((body, rgb), items) in enumerate(sorted(groups.items())):
        name = f'{body}_{i:02d}.stl'
        write_stl(os.path.join(out, name), np.concatenate([t for _, t in items]))
        entries.append({'file': name, 'body': body, 'rgba': [round(c / 255, 3) for c in rgb] + [1],
                        'parts': sorted({n.split('/')[-1] or '(unnamed)' for n, _ in items})})
    return entries
