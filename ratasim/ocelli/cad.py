"""Ocelli's meshes from its KiCad file (the submodule external/ocelli, circuit_diagram/ocelli): its board, its outline
from its Edge.Cuts (its encoders' two boards' blanks behind its rear edge left out: on the robot they stand by its
front wheels), black as its photo; every footprint's 3D model as KiCad places it (KiCad's library, downloaded at
build time as UKMARSBOT's: ukmarsbot/cad.py's placements, sources and tessellations), merged per colour, in the robot
frame (mm). Its motors, their mounts, its wheels and gears, its battery: not in its KiCad file, its maker's Fusion 360
model unpublished; drawn in model.py from its blog's drawings and its photo.

    python -m ratasim.ocelli.cad        # makes them again

Writes MESHES/<n>.stl and MESHES/manifest.json: [{"file", "rgba", "parts"}].
"""
import json
import os
import sys

import numpy as np

from . import config as O

MESHES = os.path.join(O.BUILD, 'meshes')
BOARD_RGB = (24, 24, 26)                # its solder mask, black (its photo)
LED_RGB = (40, 40, 42)                  # its emitters: KiCad's model is clear; its photo's are in black caps


def outline():
    """Its board's outline (robot frame, counter-clockwise), cut at its rear edge."""
    from ..ukmarsbot import kicad
    board = kicad.Board(O.KICAD_PCB)
    ox, oy = kicad.ORIGIN                # ukmarsbot.kicad's frame to ours
    loop = [O.to_robot(y + ox, x + oy) for x, y in board.loops()[0]]
    cut = O.REAR_EDGE_KX - O.ORIGIN_KICAD[0]
    out = []
    for i, p in enumerate(loop):        # Sutherland-Hodgman against y >= cut
        q = loop[i - 1]
        if (p[1] >= cut) != (q[1] >= cut):
            t = (cut - q[1]) / (p[1] - q[1])
            out.append((q[0] + t * (p[0] - q[0]), cut))
        if p[1] >= cut:
            out.append(p)
    return out


def _extrude(poly, z0, z1):
    from ..ukmarsbot.model import _triangulate
    tris = []
    for a, b, c in _triangulate(poly):
        tris.append([(*poly[a], z1), (*poly[b], z1), (*poly[c], z1)])
        tris.append([(*poly[a], z0), (*poly[c], z0), (*poly[b], z0)])
    for i in range(len(poly)):
        p, q = poly[i - 1], poly[i]
        tris += [[(*p, z0), (*q, z0), (*q, z1)], [(*p, z0), (*q, z1), (*p, z1)]]
    return np.array(tris, float)


def parts():
    """[(reference, model's file, rgb, triangles in the robot frame mm)] of its board's footprints on the robot."""
    from ..ukmarsbot import cad as ucad
    from ..ukmarsbot.kicad import Board
    board = Board(O.KICAD_PCB)
    # ukmarsbot.cad's frame to ours: its TO_ROBOT undone, ours done
    ours = ucad._move(-O.ORIGIN_KICAD[1], -O.ORIGIN_KICAD[0], 0) @ ucad._rot('z', 90)
    redo = ours @ np.linalg.inv(ucad.TO_ROBOT)
    behind = {f.ref or next((t[2] for t in ucad.find(f.node, 'fp_text') if t[1] == 'reference'), '')
              for f in board.footprints if f.x < O.REAR_EDGE_KX}
    out = []
    for ref, path, m in ucad.placements(board, O.BOARD_TOP_MM):
        if ref in behind:
            continue
        try:
            src = ucad.source(path, O.KICAD_PCB)
        except OSError as e:                # a model KiCad's library does not have
            print(f'Ocelli: no 3D model for {ref} ({os.path.basename(path)}): {e}', file=sys.stderr)
            continue
        for rgb, t in ucad.tessellation(src):
            if 'LED_D5.0mm' in src:
                rgb = LED_RGB
            out.append((ref, os.path.basename(src), rgb, ucad._apply(redo @ m, t)))
    return out


def build(out=MESHES):
    from ..zorobot.cad import write_stl
    groups = {BOARD_RGB: [('board', _extrude(outline(), O.BOARD_Z_MM, O.BOARD_TOP_MM))]}
    for ref, name, rgb, t in parts():
        groups.setdefault(rgb, []).append((f'{ref} {name}', t))
    os.makedirs(out, exist_ok=True)
    manifest = []
    for i, (rgb, items) in enumerate(sorted(groups.items())):
        f = f'part_{i:02d}.stl'
        write_stl(os.path.join(out, f), np.concatenate([t for _, t in items]))
        manifest.append({'file': f, 'rgba': [round(c / 255, 3) for c in rgb] + [1],
                         'parts': sorted({n for n, _ in items})})
    json.dump(manifest, open(os.path.join(out, 'manifest.json'), 'w'), indent=1)
    print(f'Ocelli: {sum(len(v) for v in groups.values())} pieces, {len(manifest)} meshes in {out}')
    return out


def ensure(out=MESHES):
    """The meshes' directory, made first if missing or older than this file, config.py or its board."""
    m = os.path.join(out, 'manifest.json')
    sources = [__file__, O.__file__, O.KICAD_PCB]
    if os.path.exists(m) and os.path.getmtime(m) >= max(map(os.path.getmtime, sources)):
        return out
    try:
        import gmsh     # noqa: F401
    except ImportError:
        raise SystemExit('Ocelli: gmsh is needed to make its parts from their 3D models (pip install -e .[cad]).')
    return build(out)


if __name__ == '__main__':
    build()
