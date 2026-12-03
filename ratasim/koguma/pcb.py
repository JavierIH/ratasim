"""KOGUMA's board from its KiCad board (hardware/ecad/KOGUMA-CHAN.MkII_v2.kicad_pcb in its repository, its Mk3's,
read at build time): its two faces drawn as textures (its tracks and its ground pour under its black solder mask, its
pads gold, its silkscreen white: lines, arcs, circles and its parts' references), and its bigger parts at their
packages' sizes where its footprints put them: its STM32F446 (LQFP-64, its leads, its marking), its drivers, its
regulators, its IMU, its op-amps, its transistors and diodes, its resonator, its buzzer, its electrolytic capacitor,
its two switches, its JST-PH connectors and its programming header. Its small passives and its LEDs are left to the
textures; its sensors' 3 mm emitters and photodiodes are cad.sensors()'s; its two encoder boards (panelled below it
in the same file) are its STEP's.

Its outline and its holes are its STEP's (its board, 基板2): cad.py cuts its top and bottom faces out of it and
gives them UVs on these textures, KiCad's board centred on the STEP's.

Frames: KiCad's in mm, y down; the robot's (cad.py, mm) x right, y forward, z up, its origin on the axle. A texture
is drawn as KiCad's top view (its rows along KiCad's y), the bottom face's too (seen through the board).
"""
import math
import os

import numpy as np

from ..kerise.cad import _kid, _kids
from ..kicad_pcb import Pcb, at as _at
from . import config as K

PCB = os.path.join(K.KOGUMA_DIR, 'hardware', 'ecad', 'KOGUMA-CHAN.MkII_v2.kicad_pcb')
PX_MM = 24                              # the textures' resolution
MAIN_MAX_Y = 134.0                      # KiCad y past which its panel holds its encoder boards, not its main board
# Its colours: a black solder mask, its copper a shade lighter under it, gold pads (ENIG), white silkscreen
MASK, COPPER, GOLD, SILK, DRILL = (16, 16, 18), (34, 34, 37), (206, 168, 92), (236, 236, 232), (8, 8, 8)
EDGE_RGB = (40, 40, 38)                 # its edges: the FR-4 under its mask
PCB_THICK_MM = 1.0

_PCB = Pcb(PCB, max_y=MAIN_MAX_Y, px_mm=PX_MM,
           colours=dict(mask=MASK, copper=COPPER, pad=GOLD, silk=SILK, drill=DRILL))
board, main_frame, footprints, pads = _PCB.board, _PCB.frame, _PCB.footprints, _PCB.pads


def textures(out):
    """pcb_top.png and pcb_bottom.png: each face as KiCad's top view draws it (ratasim/kicad_pcb.py; its board's own
    texts left out); returns its frame (KiCad mm)."""
    return _PCB.textures(out, 'pcb', texts=False)


# ---- its parts ---------------------------------------------------------------------------------------------------
CHIP, SILVER, IVORY, PIN, BLACK = (24, 24, 27), (176, 178, 182), (236, 232, 218), (214, 190, 128), (12, 12, 13)
BEIGE = (204, 190, 160)
# Its parts by footprint: (its body across its footprint's x and y, its height, its colour[, its body's centre off
# the footprint's origin]); 'leads' draws its leads from its body's edge to its pads.
PARTS = {
    'QFP50P1200X1200X160-64N': dict(body=(10.0, 10.0), h=1.6, rgb=CHIP, leads=True),           # STM32F446RET6
    'MP6550GGP': dict(body=(2.0, 3.0), h=0.9, rgb=CHIP),                        # its motors' drivers (QFN, 2 x 3)
    'MYLSM00502ERPL': dict(body=(3.0, 3.6), h=2.3, rgb=CHIP),                   # its 5 V step-up module (Murata)
    'LGA-14L_STM': dict(body=(2.5, 3.0), h=0.86, rgb=CHIP),                     # its IMU (LSM6DSR, LGA-14 2.5 x 3)
    'MSOP-8_3x3mm': dict(body=(3.0, 3.0), h=1.1, rgb=CHIP, leads=True),         # its sensors' op-amps
    'SOT95P280X145-5N': dict(body=(1.6, 2.9), h=1.45, rgb=CHIP, leads=True),    # MIC5219 3.3 V regulator
    'SOT95P237X112-3N': dict(body=(1.3, 2.9), h=1.12, rgb=CHIP, leads=True),    # IRLML6344
    'SOT-23-6': dict(body=(1.6, 2.9), h=1.1, rgb=CHIP, leads=True),
    'SOT-23': dict(body=(1.3, 2.9), h=1.0, rgb=CHIP, leads=True),
    'D_SOD-123': dict(body=(2.7, 1.6), h=1.1, rgb=CHIP, leads=True),
    'CSTNE10M0G52Z000R0': dict(body=(3.2, 1.3), h=0.8, rgb=BEIGE, centre=(-1.2, 0)),   # its 10 MHz resonator
    'SMT0540SR': dict(body=(5.0, 5.0), h=2.0, rgb=CHIP, centre=(0, 0)),         # its buzzer
    'TVAF06A020BR': dict(body=(3.5, 2.9), h=1.6, rgb=SILVER),                   # its push switch
    'SSSS810701': dict(body=(6.7, 2.6), h=1.4, rgb=SILVER, centre=(0, 0)),      # its slide switch (bottom)
}


def _quad_box(lo, hi):
    """A box's 12 triangles, outward, from its corners lo and hi."""
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    v = np.array([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                  (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], float)
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
         (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return v[np.array(f)]


def _frustum(hx, hy, z0, z1, inset):
    """A box from z0 to z1 whose top is inset on every side (a moulded package's draft): its triangles, outward."""
    lo = np.array([(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)])
    hi = lo - np.sign(lo) * inset
    v = np.array([(*p, z0) for p in lo] + [(*p, z1) for p in hi], float)
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
         (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return v[np.array(f)]


def _cylinder(r, z0, z1, n=28, a0=0.0, a1=2 * math.pi, caps=True):
    """A cylinder (or a sector of its side) along z: its triangles, outward."""
    t = np.linspace(a0, a1, n + 1)
    ring = np.stack([r * np.cos(t), r * np.sin(t)], axis=1)
    tris = []
    for i in range(n):
        p, q = ring[i], ring[i + 1]
        tris += [((*p, z0), (*q, z0), (*q, z1)), ((*p, z0), (*q, z1), (*p, z1))]
        if caps:
            tris += [((0, 0, z1), (*p, z1), (*q, z1)), ((0, 0, z0), (*q, z0), (*p, z0))]
    return np.array(tris, float)


def _place(tris, at, side, board_z):
    """Triangles drawn in a footprint's frame (mm: x and y as KiCad's, y down; z up from the board's face) to KiCad's
    frame with z up from the board's top face (a part on its bottom upside down under it)."""
    x, y, rot = at
    a = math.radians(rot)
    c, s = math.cos(a), math.sin(a)
    t = tris.copy()
    px, py = t[..., 0], t[..., 1]
    t[..., 0], t[..., 1] = x + px * c + py * s, y - px * s + py * c
    if side == 'B':
        t[..., 2] = -board_z - t[..., 2]
        t = t[:, ::-1]                  # mirrored: its winding turned back outward
    return t


def _leads(pads_, body, z, w_frac=0.6):
    """Gull-wing leads, flattened: from its body's edge out to the outer part of each pad outside it (footprint
    frame)."""
    hx, hy = body[0] / 2, body[1] / 2
    out = []
    for (px, py), (w, h) in pads_:
        if abs(px) <= hx and abs(py) <= hy:
            continue
        if abs(px) - hx > abs(py) - hy:         # off its left or right side
            x0, x1 = sorted((math.copysign(hx, px), px + math.copysign(0.2 * max(w, h), px)))
            half = min(w, h) * w_frac / 2
            out.append(_quad_box((x0, py - half, 0.0), (x1, py + half, z)))
        else:
            y0, y1 = sorted((math.copysign(hy, py), py + math.copysign(0.2 * max(w, h), py)))
            half = min(w, h) * w_frac / 2
            out.append(_quad_box((px - half, y0, 0.0), (px + half, y1, z)))
    return out


def _local_pads(f):
    """A footprint's pads in its own frame: ((x, y), (w, h) along its x and y)."""
    _x, _y, rot = _at(f)
    out = []
    for p in _kids(f, 'pad'):
        px, py, prot = _at(p)
        size = _kid(p, 'size')
        w, h = float(size[1]), float(size[2])
        if round((prot - rot) / 90) % 2:
            w, h = h, w
        out.append(((px, py), (w, h)))
    return out


def _jst(pads_):
    """A JST PH vertical header (B2B-PH-K): its ivory housing, open on top round its two pins (gold)."""
    (x0, y0), x1 = pads_[0][0], pads_[-1][0][0]
    cx = (x0 + x1) / 2
    lo, hi = (cx - 3.0, y0 - 1.7, 0.0), (cx + 3.0, y0 + 2.8, 6.0)      # 6.0 x 4.5 x 6.0
    wall = 0.6
    ivory = [_quad_box(lo, (hi[0], hi[1], 1.6))]                         # its floor
    ivory += [_quad_box((lo[0], lo[1], 1.6), (lo[0] + wall, hi[1], hi[2])),
              _quad_box((hi[0] - wall, lo[1], 1.6), (hi[0], hi[1], hi[2])),
              _quad_box((lo[0] + wall, lo[1], 1.6), (hi[0] - wall, lo[1] + wall, hi[2])),
              _quad_box((lo[0] + wall, hi[1] - wall, 1.6), (hi[0] - wall, hi[1], hi[2]))]
    pins = [_quad_box((px - 0.32, py - 0.32, 1.6), (px + 0.32, py + 0.32, 5.2)) for (px, py), _ in pads_]
    return {IVORY: ivory, PIN: pins}


def _header(pads_):
    """A 2 x 3 1.27 mm pin header: its black base, its six gold pins."""
    xs, ys = zip(*(p for p, _ in pads_))
    base = [_quad_box((min(xs) - 0.635, min(ys) - 0.635, 0.0), (max(xs) + 0.635, max(ys) + 0.635, 1.0))]
    pins = [_quad_box((x - 0.2, y - 0.2, 1.0), (x + 0.2, y + 0.2, 4.0)) for x, y in zip(xs, ys)]
    return {BLACK: base, PIN: pins}


def _electrolytic():
    """A 6.3 x 7.7 mm SMD electrolytic capacitor: its black plastic base (its + corners cut), its silver can, its
    black stripe on its - side."""
    s = 3.3
    base = [_quad_box((-s, -s, 0.0), (s, s, 1.0))]
    can = [_cylinder(3.15, 1.0, 7.7, n=32, a0=-0.65 * math.pi, a1=0.65 * math.pi, caps=False),
           _cylinder(3.15, 7.69, 7.7, n=32)]
    stripe = [_cylinder(3.16, 1.0, 7.7, n=12, a0=0.65 * math.pi, a1=1.35 * math.pi, caps=False)]
    return {BLACK: base + stripe, SILVER: can}


def parts():
    """Its parts: {rgb: [triangles]} in KiCad's frame (mm, z up from its top face), and its MCU's top (four corners,
    KiCad frame, for its marking)."""
    groups, mcu = {}, None
    thick = PCB_THICK_MM
    for name, ref, side, at, f in footprints():
        lib = name.split(':')[-1]
        pads_ = _local_pads(f)
        made = {}
        if lib.startswith('JST_PH'):
            made = _jst(pads_)
        elif lib.startswith('PinHeader_2x03'):
            made = _header(pads_)
        elif lib.startswith('CP_Elec'):
            made = _electrolytic()
        else:
            spec = next((v for k, v in PARTS.items() if lib.startswith(k)), None)
            if spec is None:
                continue
            bx, by = spec['body']
            cx, cy = spec.get('centre', (0.0, 0.0))
            h = spec['h']
            body = _frustum(bx / 2, by / 2, 0.1, h, min(0.15, h * 0.1)) + (cx, cy, 0)
            made = {spec['rgb']: [body]}
            if spec.get('leads'):
                made.setdefault(SILVER, []).extend(_leads(pads_, (bx, by), 0.2))
            if lib.startswith('QFP'):
                hx = bx / 2 - min(0.15, h * 0.1)
                mcu = _place(np.array([[(-hx, -hx, h + 0.005), (hx, -hx, h + 0.005), (hx, hx, h + 0.005),
                                        (-hx, hx, h + 0.005)]]), at, side, thick)[0]
        for rgb, tris in made.items():
            groups.setdefault(rgb, []).append(_place(np.concatenate(tris), at, side, thick))
    return {k: np.concatenate(v) for k, v in groups.items()}, mcu


def mcu_texture(path):
    """Its STM32F446's top: its marking, white on black, its pin 1's dimple."""
    from PIL import Image, ImageDraw, ImageFont
    n = 256
    img = Image.new('RGB', (n, n), CHIP)
    d = ImageDraw.Draw(img)
    font = ImageFont.load_default(size=26)
    small = ImageFont.load_default(size=20)
    for i, (s, ft) in enumerate((('STM32F446', font), ('RET6', font), ('GH24P 93', small))):
        w = d.textlength(s, font=ft)
        d.text(((n - w) / 2, 80 + i * 34), s, font=ft, fill=(150, 150, 148))
    d.ellipse((22, 22, 46, 46), fill=(54, 54, 58))                      # its pin 1's dimple (its pads' -x -y corner)
    img.save(path)
