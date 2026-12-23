"""Fujin's meshes from its STEP (boards/Fujin_V1/Fujin_Body_Full.step in its repository: its board with every
component and its mechanics): every part where the STEP puts it, tessellated with gmsh (ratasim/meshes.py) and
merged per moving body and colour, in the robot frame (mm: x right, y forward, z up, origin on the axle between
the wheels, found from the two tyres). Its board's two faces textured with its team's photos of them (board.py: its
art, printed in colour, is in none of its files); the black printed caps its IR sensors wear in its photos (not in its
STEP) made here, round each emitter and phototransistor pair.

    python -m ratasim.fujin.cad [STEP OUT_DIR]

The simulator calls ensure(), which needs gmsh only when the meshes are missing or older than the STEP, this file or
board.py.

Writes OUT_DIR/<body>_<n>.stl, OUT_DIR/board_{top,bottom}.obj and .png (its faces, UVs on their textures) and
OUT_DIR/manifest.json: [{"file", "body", "rgba", "parts"[, "texture"]}], body in chassis, wheel_l, wheel_r.
"""
import json
import math
import os
import sys

import numpy as np

from ..made import alone, fresh
from ..meshes import gmsh_model, merged, solid, step_parts, write_flat_faces
from . import board as B
from . import config as F

WHEEL_PARTS = ('pneu_miniz', 'MM_wheel', 'spur_gear', 'MM_Encoder_hub')     # turn with the wheel
TYRE = 'pneu_miniz'

# Its colours, as in its team's photos (raiju.team/fujin: the robot on a table, its board from below and from above,
# its printed frame, its fan), not the STEP's (a pink frame, light grey tyres, every uncoloured part blue).
BOARD_RGB = (105, 178, 212)         # its board, printed sky blue (its art left out; darker than in its photos,
                                    # which the studio's lights wash out)
PRINTED_RGB = (34, 34, 36)          # its frame, wheels, encoders' hubs and fan: black PLA
TYRE_RGB = (22, 22, 22)
# Its fan's coreless motor (the 8523 standing on the board, 26.5 mm tall; the wheels' are lying), as a drone's: a polished
# aluminium can, a steel shaft out of its bottom, a black plastic rear cap.
FAN_MOTOR_RGB = (118, 121, 128)       # polished aluminium (lighter ones wash out to white under the studio's lights)
FAN_SHAFT_RGB = (85, 87, 93)
FAN_CAP_RGB = (30, 30, 33)
FAN_SHAFT_MM = 3.0                  # up to here (from the STEP's floor) the shaft; the can over it
FAN_CAP_MM = 25.38                  # from here the cap (both on rings of the STEP's vertices, so a clean edge)
METAL_RGB = (190, 192, 198)
PART_RGB = (                        # name contains: colour
    (('MM_frame', 'MM_wheel', 'MM_Encoder_hub', 'MM_fan'), PRINTED_RGB),
    ((TYRE,), TYRE_RGB),
    (('spur_gear',), (236, 236, 230)),               # white
    (('MM_8523_motor',), (40, 40, 44)),               # its coreless motors' black cans
    (('SKF_', 'Cylinder', 'screw'), METAL_RGB),      # the wheels' bearings, its pin header, its screws
    (('cap0603',), (160, 125, 85)),
    (('SW3dPS-0603', 'CircuitWorks-SOT-223', 'b3u-1000p'), (25, 25, 25)),
    (('ws2812B',), (240, 240, 232)),
    (('9.6.1.1', '9.63.1.1'), (235, 228, 210)),      # its JST connectors
)
UNCOLOURED = (0, 0, 255)            # what gmsh gives a part with no colour in the STEP
# Its IR sensors' caps (its photos: black PLA, as its frame): each a block round its emitter and its phototransistor,
# both lying along the sensor's axis, its section two round lobes over them down to the board, a hole for each, its
# front flush with theirs.
CAP_LEN_MM = 6.0
CAP_RADIUS_MM = 3.7                 # its lobes' (the emitters are 5 mm LEDs, 5.9 at their flange)
CAP_HOLES_MM = (2.6, 2.75)          # its holes' radii: the emitter's, the phototransistor's can's


def colour(name, rgb, tris):
    """Its colour (as its photos show), by its name or, for the STEP's unnamed parts, by its size and place (tris in
    the robot frame)."""
    v = tris.reshape(-1, 3)
    size = sorted(v.max(0) - v.min(0))
    if size[0] < 2 and size[2] > 70:
        return BOARD_RGB
    for keys, c in PART_RGB:
        if any(k in name for k in keys):
            return c
    if tuple(rgb) != UNCOLOURED:
        return tuple(rgb)
    if np.abs((v.min(0) + v.max(0))[1:] / 2).max() < 0.5:
        return METAL_RGB            # on the axle: its bearings' balls and rings
    if size[2] > 20:
        return PRINTED_RGB          # its 3S battery's cells, wrapped in black tape
    if len(tris) > 5000 or max(size) > 12:
        return METAL_RGB            # its phototransistors' cans, the header's pins
    if size[0] > 5 and len(tris) < 400:
        return (225, 225, 235)      # its emitters: water-clear 5 mm LEDs
    if 5.5 < size[2] < 6:
        return (200, 165, 90)       # the sensors' bent leads
    return (22, 22, 24)             # small components' bodies


def body(name, tris):
    if any(k in name for k in WHEEL_PARTS):
        return 'wheel_l' if tris[..., 0].mean() < 0 else 'wheel_r'
    return 'chassis'


def caps(parts):
    """The caps' triangles (robot frame, mm): for each sensor (config.IR_SENSORS: its emitter's centre and axis), the
    parts lying by its emitter (their centres within 8 mm of it, 2 to 5 mm over the board), its phototransistor the
    biggest of them besides the emitter."""
    top = F.PCB_BOTTOM_MM + 1.5
    out = []
    for _, (x, y), deg in F.IR_SENSORS.values():
        a = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
        side = np.array([a[1], -a[0]])            # its local x (right of its axis)
        near = []
        for _, _, t in parts:
            v = t.reshape(-1, 3)
            c = (v.min(0) + v.max(0)) / 2
            if np.hypot(c[0] - x, c[1] - y) < 8 and top + 2 < c[2] < top + 5:
                near.append((len(t), c, v))
        emitter = min(near, key=lambda n: np.hypot(n[1][0] - x, n[1][1] - y))
        pt = max((n for n in near if n is not emitter), key=lambda n: n[0])
        front = max(float(((v[:, :2] - (x, y)) @ a).max()) for _, _, v in near)
        z = emitter[1][2]
        lobes = ((0.0, CAP_HOLES_MM[0]), (float((pt[1][:2] - (x, y)) @ side), CAP_HOLES_MM[1]))
        y0 = front - CAP_LEN_MM                     # local: x right, y along its axis from the emitter, z up
        lo, hi = min(u for u, _ in lobes), max(u for u, _ in lobes)
        with gmsh_model() as gmsh:
            occ = gmsh.model.occ
            block = [(3, occ.addCylinder(u, y0, z, 0, CAP_LEN_MM, 0, CAP_RADIUS_MM)) for u, _ in lobes]
            block += [(3, occ.addBox(lo, y0, top, hi - lo, CAP_LEN_MM, z + CAP_RADIUS_MM - top)),
                      (3, occ.addBox(lo - CAP_RADIUS_MM, y0, top, hi - lo + 2 * CAP_RADIUS_MM, CAP_LEN_MM, z - top))]
            body, _ = occ.fuse(block[:1], block[1:])
            cut = [(3, occ.addCylinder(u, y0 - 1, z, 0, CAP_LEN_MM + 2, 0, r)) for u, r in lobes]
            cut.append((3, occ.addBox(lo - 10, y0 - 1, top - 10, hi - lo + 20, CAP_LEN_MM + 2, 10)))
            body, _ = occ.cut(body, cut)
            t = solid(gmsh, (0, 1.0), 16, body)
        xy = (x, y) + t[..., :1] * side + t[..., 1:2] * a
        out.append(np.concatenate([xy, t[..., 2:]], axis=-1))
    return np.concatenate(out)


def board_faces(tris, out):
    """The board's triangles: its top and bottom faces written as board_top.obj and board_bottom.obj, UVs on their
    textures (board.py); the rest (its edges, its holes' walls) returned."""
    return write_flat_faces(os.path.join(out, 'board_'), tris, lambda v: B.uv(v[:, :2]))


def build(step=F.CAD_STEP, out=F.CAD_MESHES):
    B.download()
    parts = step_parts(step)
    tyres = [t.reshape(-1, 3) for n, _, t in parts if TYRE in n]
    if len(tyres) != 2:
        raise SystemExit(f'Fujin: expected two tyres ({TYRE}) in its STEP, found {len(tyres)}')
    axle = np.mean([(v.min(0) + v.max(0)) / 2 for v in tyres], axis=0)
    if np.abs(axle - F.AXLE_IN_STEP_MM).max() > 0.5:
        raise SystemExit(f'Fujin: its tyres centred at {axle.round(2)}, not at {F.AXLE_IN_STEP_MM} (config.py)')
    os.makedirs(out, exist_ok=True)
    B.textures(out, BOARD_RGB)
    manifest = [{'file': f'board_{face}.obj', 'body': 'chassis', 'rgba': [1, 1, 1, 1], 'parts': ['Board'],
                 'texture': f'board_{face}.png'} for face in ('top', 'bottom')]
    groups = {}
    for name, rgb, t in parts:
        t = t - axle
        if '8523_motor' in name and np.ptp(t[..., 2]) > 20:
            z = t[..., 2] + axle[2]
            shaft, cap = z.max(1) <= FAN_SHAFT_MM + 0.01, z.min(1) >= FAN_CAP_MM
            for sel, c in ((shaft, FAN_SHAFT_RGB), (~shaft & ~cap, FAN_MOTOR_RGB), (cap, FAN_CAP_RGB)):
                groups.setdefault((body(name, t[sel]), c), []).append((name, t[sel]))
            continue
        rgb = colour(name, rgb, t)
        if rgb == BOARD_RGB:
            t = board_faces(t, out)
        groups.setdefault((body(name, t), rgb), []).append((name, t))
    parts = [(n, rgb, t - axle) for n, rgb, t in parts]
    groups.setdefault(('chassis', PRINTED_RGB), []).append(('IR sensors\' caps', caps(parts)))
    manifest += merged(groups, out)
    json.dump(manifest, open(os.path.join(out, 'manifest.json'), 'w'), indent=1)
    print(f'{len(parts)} parts, {sum(len(t) for *_, t in parts)} triangles, {len(manifest)} meshes in {out}')
    return out


@alone(F.BUILD)
def ensure(step=F.CAD_STEP, out=F.CAD_MESHES):
    """The meshes' directory, built first if they are missing or older than the STEP, this file (its colours, its
    caps) or board.py (its textures)."""
    m = os.path.join(out, 'manifest.json')
    if fresh([m], [__file__, B.__file__, step]):
        return out
    if not os.path.exists(step):
        raise SystemExit(f'Fujin: its STEP is missing ({step}): git submodule update --init external/fujin')
    print('Fujin: its meshes from its STEP (once, about two minutes)', flush=True)
    build(step, out)
    return out


if __name__ == '__main__':
    build(*sys.argv[1:3])
