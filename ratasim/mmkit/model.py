"""The MuJoCo scene with the MMkit: the maze (ratasim/model.py) and the robot as its photo shows it
(external/ported-micromouse/doc/MMKit-micromouse.jpg, measured: photo.py, config.py) and its firmware's sizes (its
wheels' 30.9 mm, their 88.9 mm track): its green board (its wheels in cut-outs), its two black steppers back to back on
its axle (a white label on them), their aluminium brackets (their feet under four nuts beside its wheels), its wheels
(three black O-rings on a turned aluminium hub), its battery holder with four AA cells two by two (green and copper, as
its photo's) and the dark bar along its front, its four sensors in black sleeves, its red and green LEDs, its selector,
its skids. Its collisions: its board's outline up to its steppers' top (walls only), its two tyres as single contact
points in their middles (thin ellipsoids: its turns' steps, STEPS_FOR_360DEG, measured on the real one, give its track
from there), two skids under its board's ends. Its kit's own design is not published: all of this is ours, sized from
that photo."""
import math
import os
import re

from .. import config as RC
from ..hand import hand_xml
from ..made import alone
from ..model import MM, ROBOT_GROUP, WALL_GROUP, _f, inertia, maze_xml, torus_mesh_xml, wire_xml
from . import config as M

ART = os.path.join(M.BUILD, 'art')        # its board's texture and face, its label (made by ensure_art)

SKID_GAP_MM = 0.3                   # its skids over the floor standing level: it stands on its wheels
GREEN = '0.05 0.42 0.18 1'
COPPER = '0.55 0.33 0.17 1'
CELL_L_MM, CELL_R_MM = 50.5, 7.25     # an AA cell
STEEL = '0.72 0.72 0.74 1'
BLACK = '0.07 0.07 0.08 1'
ALU = '0.6 0.61 0.63 1'
WHITE = '0.93 0.93 0.92 1'


def outline(n=10):
    """Its board's outline (robot frame, mm, counter-clockwise), its wheels' cut-outs left out (convex: its walls'
    collisions): its straight tail and sides (measured: config.py), its tail's corners rounded a little (its photo),
    its front corners' arcs (measured), its front edge straight between them (hidden in its photo)."""
    y0, y1 = M.BOARD_Y_MM
    h, r = M.BOARD_W_MM / 2, M.NOSE_R_MM
    cy = y1 - r
    pts = [(-h + 2, y0), (h - 2, y0), (h, y0 + 2)]
    pts += [(h - r + r * math.cos(math.radians(90 * k / n)), cy + r * math.sin(math.radians(90 * k / n)))
            for k in range(n + 1)]
    pts += [(-(h - r) + r * math.cos(math.radians(90 + 90 * k / n)), cy + r * math.sin(math.radians(90 + 90 * k / n)))
            for k in range(n + 1)]
    return pts + [(-h, y0 + 2)]


def outline_cut():
    """Its board's outline with its wheels' cut-outs (config.WHEEL_CUT_MM): its top face."""
    h = M.BOARD_W_MM / 2
    cx, c = M.WHEEL_CUT_MM
    pts = outline()
    right = [(h, -c), (cx, -c), (cx, c), (h, c)]
    left = [(-h, c), (-cx, c), (-cx, -c), (-h, -c)]
    return pts[:3] + right + pts[3:-1] + left + pts[-1:]


def _clip(poly, a, b, c):
    """A convex polygon's part where a x + b y <= c."""
    out = []
    for k in range(len(poly)):
        p, q = poly[k - 1], poly[k]
        fp, fq = a * p[0] + b * p[1] - c, a * q[0] + b * q[1] - c
        if fq <= 0:
            if fp > 0:
                t = fp / (fp - fq)
                out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
            out.append(q)
        elif fp <= 0:
            t = fp / (fp - fq)
            out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    return out


def board_pieces():
    """Its board in three convex pieces, its wheels' cut-outs left out: behind them, between them, ahead of them."""
    cx, c = M.WHEEL_CUT_MM
    poly = outline()
    middle = _clip(_clip(_clip(_clip(poly, 0, 1, c), 0, -1, c), 1, 0, cx), -1, 0, cx)
    return [_clip(poly, 0, 1, -c), middle, _clip(poly, 0, -1, -c)]


def defaults_xml():
    return (f'<default class="mkpart"><geom group="{ROBOT_GROUP}" contype="0" conaffinity="0" mass="0"/></default>'
            '<default class="mkhull"><geom group="3" contype="2" conaffinity="0" rgba="0 0 1 0.1" mass="0" friction="0.3"/></default>'
            '<default class="mkskid"><geom group="3" contype="2" conaffinity="1" rgba="0 0 1 0.3" mass="0" friction="0.1 0.001 0.0001" solref="0.01 3"/></default>'
            f'<default class="mktire"><geom group="3" contype="2" conaffinity="1" rgba="0 0 0 0.3" friction="{M.TYRE_FRICTION} 0.005 0.0001" condim="3" solref="0.004 1"/></default>')


# ---- its board's face and its label: textures drawn from its photo ----------------------------------------------
TEX_PX_MM = 12
MASK, TRACK, PAD, SILK, HOLE = (16, 104, 50), (40, 140, 72), (206, 172, 96), (238, 238, 232), (12, 30, 18)


def _frame():
    h = M.BOARD_W_MM / 2
    return -h, M.BOARD_Y_MM[0], h, M.BOARD_Y_MM[1]


def board_texture(path):
    """Its board's top face as its photo shows it (ours: its design is not published): a green mask, its tracks a
    lighter green under it, its pads and vias, its silkscreen (its parts' outlines, SRCH by its selector, its Info
    box, its name)."""
    import random
    from PIL import Image, ImageDraw, ImageFont
    x0, y0, x1, y1 = _frame()
    k = TEX_PX_MM
    img = Image.new('RGB', (int((x1 - x0) * k), int((y1 - y0) * k)), MASK)
    d = ImageDraw.Draw(img)

    def px(x, y):
        return (x - x0) * k, (y1 - y) * k

    def track(pts, w=0.5):
        d.line([px(*p) for p in pts], fill=TRACK, width=max(1, int(w * k)), joint='curve')

    def pad(x, y, r=0.8, hole=0.4):
        (cx, cy) = px(x, y)
        d.ellipse((cx - r * k, cy - r * k, cx + r * k, cy + r * k), fill=PAD)
        if hole:
            d.ellipse((cx - hole * k, cy - hole * k, cx + hole * k, cy + hole * k), fill=HOLE)

    def rect(xa, ya, xb, yb, w=0.25, fill=None):
        a, b = px(xa, yb), px(xb, ya)
        d.rectangle((a, b), outline=SILK, width=max(1, int(w * k)), fill=fill)

    def text(s, x, y, h=2.0, angle=0):
        font = ImageFont.load_default(size=int(h * k))
        box = font.getbbox(s)
        g = Image.new('L', (box[2] + 4, box[3] + 4), 0)
        ImageDraw.Draw(g).text((2, 2), s, font=font, fill=255)
        g = g.rotate(angle, expand=True)
        cx, cy = px(x, y)
        img.paste(SILK, (int(cx - g.width / 2), int(cy - g.height / 2)), g)

    rng = random.Random(7)
    # its tracks: from its MCU to its sensors, its drivers, its connectors (45 degree bends)
    for tx, ty in ((-42, 50), (42, 50), (-28, 62), (28, 62), (-33, -24), (-21, -24), (9, -24), (26, -25),
                   (44, 28), (24, 19), (0, -23), (-24, 8)):
        for j in range(3):
            sx, sy = 3 + rng.uniform(-4, 4), 21 + rng.uniform(-3, 3)
            mid = (sx + (tx - sx) * 0.5 + j, sy + j * 0.9)
            track([(sx, sy), mid, (tx + j * 0.9, mid[1] + (ty - mid[1]) * 0.6), (tx + j * 0.9, ty)])
    for _ in range(40):                       # its vias
        pad(rng.uniform(-38, 38), rng.uniform(-27, 70), 0.45, 0.2)
    # its edge: a silkscreen line along it
    pts = [px(*p) for p in outline_cut()]
    d.line(pts + pts[:1], fill=SILK, width=max(1, int(0.3 * k)))
    # its parts' pads and outlines, where its photo shows them (its orthophoto at its board's height, +-2 mm)
    rect(-37, -27, -29, -20.5)                                    # its selector
    d.rectangle((*px(-47.5, -24), *px(-37.5, -29.5)), fill=(214, 190, 150))     # its tan label
    text('SRCH', -42.5, -26.8, 2.4)
    rect(-3, -26, 4, -19.5)                                       # its button
    for cx in (-21.0, 11.0):                                      # its steppers' connectors
        rect(cx - 6.8, -23.5, cx + 6.8, -17.0)
        for i in range(4):
            pad(cx - 3.75 + 2.5 * i, -21.2, 0.75)
    rect(-2, 16, 8, 26)                                           # its ATmega32U4
    rect(10, 18, 16, 23)                                          # an SO-8 beside it
    for cx, cy in ((-24, 22), (30, -10)):                         # its drivers (assumed)
        rect(cx - 3, cy - 3, cx + 3, cy + 3)
    for x, y in ((44.3, 28.6), (24.1, 19.6)):                     # its LEDs
        d.ellipse((*px(x - 3, y + 3), *px(x + 3, y - 3)), outline=SILK, width=max(1, int(0.25 * k)))
        pad(x - 1.27, y, 0.8)
        pad(x + 1.27, y, 0.8)
        text('+', x - 4, y, 2.0)
    for gx in range(3):                                           # its ICSP header's pads
        for gy in range(2):
            pad(26 + 2.54 * gx, -26 + 2.54 * gy, 0.75)
    rect(13, -29, 19, -26.5)                                      # its fuse
    rect(28, 24, 37, 56, 0.3, fill=SILK)                          # its Info box
    text('Info:', 32.5, 48, 2.4, 90)
    d.rectangle((*px(31, 44), *px(34, 27)), fill=MASK)
    text('MOUSE.A8', -12, -27.6, 1.6)
    text('MMkit', -14, 12, 3.0)
    text('UTAD', -10, 44, 2.2)
    for name, (_, _, (x, y), deg) in M.IR_SENSORS.items():       # its sensors' pads, behind them
        a = math.radians(deg)
        n = (-math.sin(a), math.cos(a))
        back = 12.0 if name in ('LF', 'RF') else 9.0
        for off in (-2.5, 2.5):
            pad(x + n[0] * off - math.cos(a) * back, y + n[1] * off - math.sin(a) * back, 0.8)
    img.save(path)


def label_texture(path):
    """Its maker's label on its steppers (its photo): white, its name in dark blue, a line in light blue."""
    from PIL import Image, ImageDraw, ImageFont
    img = Image.new('RGB', (560, 280), (240, 240, 236))
    d = ImageDraw.Draw(img)
    d.text((280, 120), 'globaltronic', font=ImageFont.load_default(size=78), fill=(30, 40, 70), anchor='mm')
    d.text((250, 200), 'spreading innovation', font=ImageFont.load_default(size=34), fill=(60, 150, 210), anchor='mm')
    img.save(path)


def _quad_obj(path, corners, uvs=((0, 0), (1, 0), (1, 1), (0, 1))):
    with open(path, 'w') as f:
        f.write(''.join(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in corners))
        f.write(''.join(f'vt {u} {v}\n' for u, v in uvs))
        f.write('f 1/1 2/2 3/3\nf 1/1 3/3 4/4\n')


@alone(M.BUILD)
def ensure_art(out=ART):
    """Its board's top face (board_top.obj, UVs on board_top.png) and its label (label.obj, label.png), made if
    missing or older than this file."""
    files = [os.path.join(out, n) for n in ('board_top.png', 'board_top.obj', 'label.png', 'label.obj')]
    if all(os.path.exists(f) and os.path.getmtime(f) >= os.path.getmtime(__file__) for f in files):
        return out
    from ..ukmarsbot.model import _triangulate
    os.makedirs(out, exist_ok=True)
    board_texture(files[0])
    x0, y0, x1, y1 = _frame()
    poly = outline_cut()
    with open(files[1], 'w') as f:
        f.write(''.join(f'v {x:.4f} {y:.4f} {M.BOARD_TOP_MM:.4f}\n' for x, y in poly))
        f.write(''.join(f'vt {(x - x0) / (x1 - x0):.5f} {(y - y0) / (y1 - y0):.5f}\n' for x, y in poly))
        f.write(''.join(f'f {a + 1}/{a + 1} {b + 1}/{b + 1} {c + 1}/{c + 1}\n' for a, b, c in _triangulate(poly)))
    label_texture(files[2])
    z = M.WHEEL_RADIUS_MM + M.MOTOR_SIDE_MM / 2 + 0.1
    _quad_obj(files[3], [(-14, -7, z), (14, -7, z), (14, 7, z), (-14, 7, z)])
    return out


def assets_xml():
    top = M.MOTOR_SIDE_MM / 2 + M.WHEEL_RADIUS_MM + 1.0
    hull = [(x, y, z) for z in (M.BOARD_Z_MM, top) for x, y in outline()]
    d = ensure_art()
    out = f'<mesh name="mk_hull" vertex="{" ".join(_f(*(c * MM for c in p)) for p in hull)}"/>'
    for k, piece in enumerate(board_pieces()):
        board = [(x, y, z) for z in (M.BOARD_Z_MM, M.BOARD_TOP_MM - 0.01) for x, y in piece]
        out += f'<mesh name="mk_board{k}" vertex="{" ".join(_f(*(c * MM for c in p)) for p in board)}"/>'
    for n in ('board_top', 'label'):
        out += (f'<mesh name="mk_{n}" file="{d}/{n}.obj" scale="{_f(MM, MM, MM)}" inertia="shell"/>'
                f'<texture name="mk_{n}" type="2d" file="{d}/{n}.png"/>'
                f'<material name="mk_{n}" texture="mk_{n}" specular="0.3" shininess="0.4"/>')
    r = M.WHEEL_RADIUS_MM
    return out + torus_mesh_xml('mk_oring', r - 1.45, 1.45)


def _box(c, half, rgba, euler=None):
    e = f' euler="{_f(*euler)}"' if euler else ''
    return (f'<geom class="mkpart" type="box" pos="{_f(*(v * MM for v in c))}" size="{_f(*(v * MM for v in half))}"'
            f'{e} rgba="{rgba}"/>')


def _cyl(a, b, r, rgba):
    return f'<geom class="mkpart" type="cylinder" fromto="{_f(*(v * MM for v in a + b))}" size="{r * MM:.6g}" rgba="{rgba}"/>'


def _bolt(x, y, z):
    """A hex bolt's head (the holder's bar's) on a washer."""
    return _cyl((x, y, z), (x, y, z + 0.4), 2.6, STEEL) + _cyl((x, y, z + 0.4), (x, y, z + 2.0), 2.2, '0.66 0.66 0.68 1')


def _nut(x, y, z):
    """A washer, a hex nut and its screw's end through it (its brackets' feet: its photo)."""
    return (_cyl((x, y, z), (x, y, z + 0.5), 3.4, STEEL)
            + _cyl((x, y, z + 0.5), (x, y, z + 2.9), 2.8, '0.66 0.66 0.68 1')
            + _cyl((x, y, z + 2.9), (x, y, z + 5.0), 1.45, STEEL))


def _led(name, x, y, rgba):
    """A 5 mm LED, standing."""
    z = M.BOARD_TOP_MM
    return (_cyl((x, y, z), (x, y, z + 1.0), 2.9, rgba) + _cyl((x, y, z + 1.0), (x, y, z + 6.0), 2.5, rgba)
            + f'<geom name="{name}" class="mkpart" type="sphere" pos="{_f(x * MM, y * MM, (z + 6.0) * MM)}" '
              f'size="{2.5 * MM:.6g}" rgba="{rgba}"/>')


def _sleeve(x, y, deg, z, r, length, face):
    """A sensor in a black sleeve lying on its board, its open end at (x, y), looking along deg."""
    a = math.radians(deg)
    d = (math.cos(a), math.sin(a))
    back = (x - d[0] * length, y - d[1] * length, z)
    out = _cyl(back, (x, y, z), r, BLACK)
    out += _cyl((x - d[0] * 0.4, y - d[1] * 0.4, z), (x + d[0] * 0.05, y + d[1] * 0.05, z), r - 0.8, face)
    for off in (-1.27, 1.27):                                # its leads, down to its board behind it
        n = (-d[1] * off, d[0] * off)
        out += _cyl((back[0] + n[0], back[1] + n[1], z - 1.0),
                    (back[0] + n[0] - d[0] * 2.5, back[1] + n[1] - d[1] * 2.5, M.BOARD_TOP_MM), 0.25, STEEL)
    return out


def parts_xml():
    z, s = M.WHEEL_RADIUS_MM, M.MOTOR_SIDE_MM / 2
    top = M.BOARD_TOP_MM
    inner = M.TRACK_MM / 2 - M.TYRE_W_MM / 2 - 2.0            # its brackets' outer faces
    nx, ny, nz = M.BRACKET_NUT_MM
    out = ''.join(f'<geom class="mkpart" type="mesh" mesh="mk_board{k}" rgba="{GREEN}"/>' for k in range(3))
    out += '<geom class="mkpart" type="mesh" mesh="mk_board_top" material="mk_board_top"/>'
    for sx in (-1, 1):
        mx = sx * (inner - 1.5 - 16.0)
        out += _box((mx, 0, z), (16.0, s - 0.3, s - 0.3), '0.13 0.13 0.14 1')               # a stepper: its caps
        out += _box((mx - sx * 2.0, 0, z), (9.0, s, s), BLACK)                              # its laminations' stack
        for k in range(-4, 5):
            out += _box((mx - sx * 2.0 + 2.0 * k, 0, z), (0.15, s + 0.04, s + 0.04), '0.1 0.1 0.11 1')
        # its bracket: a plate against its stepper's face, as long as its feet are apart, bent out over its board at
        # each end into a foot under a nut (its photo: the nuts measured, config.BRACKET_NUT_MM)
        foot = 2.0                                          # its feet's thickness (assumed; its nuts' height: +-1.3)
        h = (z + s + 2.0 - top - foot) / 2
        out += _box((sx * (inner - 1.0), 0, top + foot + h), (1.0, ny + 4.0, h), ALU)
        for sy in (-1, 1):
            out += _box((sx * (inner + nx + 4.0) / 2, sy * ny, top + foot / 2), ((nx + 4.0 - inner) / 2, 4.0, foot / 2),
                        ALU)
            out += _nut(sx * nx, sy * ny, top + foot)
        for y in (-6.0, 6.0):                                # its stepper's screws through its plate
            out += _cyl((sx * inner, y, z + y), (sx * (inner + 0.8), y, z + y), 1.6, STEEL)
    out += '<geom class="mkpart" type="mesh" mesh="mk_label" material="mk_label"/>'          # its label
    # its steppers' leads (black, green, blue, red), from between them to their connectors at its tail
    for k, cx in enumerate((-21.0, 11.0)):
        sx = -1 if k == 0 else 1
        out += _box((cx, -20.25, top + 3.5), (6.25, 2.9, 3.5), '0.93 0.92 0.88 1')         # a JST-XH, 4 pins
        for i, rgba in enumerate(('0.06 0.06 0.06 1', '0.1 0.62 0.3 1', '0.12 0.3 0.85 1', '0.86 0.1 0.25 1')):
            dx = 0.85 * (i - 1.5)
            out += wire_xml([(sx * 2.5 + dx, -6.0, z + s), (sx * 6.0 + dx, -3.0 + 4 * k, z + s + 16.0),
                             (cx + 10.0 * sx + dx, -12.0, z + s + 12.0), (cx + 2.5 * (i - 1.5), -19.5, top + 9.0),
                             (cx + 2.5 * (i - 1.5), -20.0, top + 7.0)], 0.5, rgba, 'mkpart', n=18)
    # its ATmega32U4 (TQFP-44), an SO-8 beside it, its drivers (where: assumed)
    out += _box((3.0, 21.0, top + 0.6), (5.0, 5.0, 0.6), '0.09 0.09 0.1 1')
    out += _box((13.0, 20.5, top + 0.75), (2.5, 2.0, 0.75), '0.09 0.09 0.1 1')
    for c in ((-24.0, 22.0), (30.0, -10.0)):
        out += _box((*c, top + 0.45), (2.5, 2.5, 0.45), '0.09 0.09 0.1 1')
    # its battery: four AA cells two by two in a holder across it (its photo: the top two measured, config.CELLS_MM;
    # its end's four contacts), ribs between them; a dark printed bar along its front, bolted down
    cx0, cy0, pitch = M.CELLS_MM
    half_y = pitch / 2 + CELL_R_MM + 1.2
    hx = CELL_L_MM / 2 + 3.0
    zc = [top + 1.0 + CELL_R_MM + 1.0, top + 1.0 + CELL_R_MM + 1.0 + pitch]                 # its cells' axes' heights
    zt = zc[1] + CELL_R_MM * 0.5                                                           # its sides up to there
    out += _box((cx0, cy0, top + 0.5), (hx, half_y, 0.5), BLACK)                          # its floor
    for sy in (-1, 1):                                                                     # its sides
        out += _box((cx0, cy0 + sy * (half_y - 0.6), (top + zt) / 2), (hx, 0.6, (zt - top) / 2), BLACK)
    out += _box((cx0, cy0, (zc[0] + zc[1]) / 2), (hx - 1.0, 0.8, (zc[1] - zc[0]) / 2), BLACK)   # its middle rib
    for sx in (-1, 1):                                                                     # its ends
        ex = cx0 + sx * (hx - 1.0)
        out += _box((ex, cy0, (top + zt) / 2), (1.0, half_y, (zt - top) / 2), BLACK)
        for zz in zc:
            for sy in (-1, 1):
                yy = cy0 + sy * pitch / 2
                out += _cyl((ex + sx * 1.0, yy, zz), (ex + sx * 1.05, yy, zz), 4.0, '0.2 0.2 0.22 1')   # its contacts
                out += _cyl((ex + sx * 1.0, yy, zz), (ex + sx * 1.1, yy, zz), 2.2, STEEL)
    ex = CELL_L_MM / 2
    for j, zz in enumerate(zc):
        for i, sy in enumerate((-1, 1)):
            yy = cy0 + sy * pitch / 2
            pos = ex if (i + j) % 2 == 0 else -ex                     # in series: one each way
            mid = -pos + 2 * pos * 0.62
            out += _cyl((cx0 - pos, yy, zz), (cx0 + mid, yy, zz), CELL_R_MM - 0.05, '0.1 0.45 0.15 1')
            out += _cyl((cx0 + mid, yy, zz), (cx0 + pos, yy, zz), CELL_R_MM, COPPER)
    bar_y = cy0 + half_y + 3.0
    out += _box((cx0 + 1.5, bar_y, top + 3.5), (24.0, 3.0, 3.5), '0.22 0.22 0.23 1')      # its bar (its photo)
    for bx in (-13.0, 17.0):
        out += _bolt(bx, bar_y, top + 7.0)
    # its sensors (its photo: config.IR_SENSORS): its fronts in black sleeves 10 mm across, its diagonals in smaller
    # ones, their emitters' domes at their ends
    for name, (_, _, (x, y), deg) in M.IR_SENSORS.items():
        if name in ('LF', 'RF'):
            out += _sleeve(x, y, deg, M.IR_Z_MM, 5.0, 11.0, '0.16 0.15 0.18 1')
        else:
            out += _sleeve(x, y, deg, M.IR_Z_MM, 3.5, 8.0, '0.75 0.75 0.8 1')
    out += _led('led_red', 44.3, 28.6, '0.85 0.08 0.06 1')                # its photo, +-1.5 mm
    out += _led('led_green', 24.1, 19.6, '0.12 0.72 0.22 1')
    out += _box((-33.0, -23.75, top + 1.5), (3.0, 3.25, 1.5), '0.1 0.1 0.11 1')              # its selector (black)
    for y in (-25.2, -22.3):
        out += _box((-33.8, y, top + 3.1), (1.0, 0.9, 0.3), WHITE)
    out += _box((0.5, -22.75, top + 1.6), (3.0, 3.0, 1.6), '0.2 0.2 0.22 1')                # its button
    out += _cyl((0.5, -22.75, top + 3.2), (0.5, -22.75, top + 4.2), 1.75, '0.8 0.8 0.78 1')
    out += _box((44.5, -26.0, top + 0.2), (3.8, 3.0, 0.2), '0.84 0.75 0.59 1')               # a tan pad by its nut
    for y in (M.BOARD_Y_MM[0] + 4, M.BOARD_Y_MM[1] - 6):                                    # its skids' pads
        out += _box((0, y, M.BOARD_Z_MM / 2), (6.0, 3.0, M.BOARD_Z_MM / 2 - 0.1), '0.75 0.62 0.42 1')
    return out


def wheels_xml():
    r = M.WHEEL_RADIUS_MM
    w = M.TYRE_W_MM / 2
    out = ''
    for side, sx in (('l', -1), ('r', 1)):
        x = sx * M.TRACK_MM / 2
        orings = ''.join(f'<geom class="mkpart" type="mesh" mesh="mk_oring" pos="{_f((-w + 1.5 + k * 3.0) * MM, 0, 0)}" '
                         f'rgba="{BLACK}"/>' for k in range(3))
        out += f'''
      <body name="wheel_{side}" pos="{_f(x * MM, 0, r * MM)}">
        <joint name="wheel_{side}" type="hinge" axis="-1 0 0" armature="{M.ROTOR_INERTIA:.3g}"/>
        <geom name="tire_{side}" class="mktire" type="ellipsoid" size="{_f(1.0 * MM, r * MM, r * MM)}" mass="0.012"/>
        {orings}{_cyl((-w - 0.2, 0, 0), (w + 0.2, 0, 0), r - 2.6, ALU)}
        {_cyl((sx * (w + 0.2), 0, 0), (sx * (w + 0.6), 0, 0), r - 3.6, ALU)}{_cyl((sx * (w + 0.6), 0, 0), (sx * (w + 1.2), 0, 0), 3.0, ALU)}
        {_cyl((sx * (w + 1.2), 0, 0), (sx * (w + 1.3), 0, 0), 1.4, '0.25 0.25 0.27 1')}
      </body>'''
    return out


def robot_xml(start_xy=(0.5, 0.5), prefix=''):
    """The robot; with a prefix on its bodies', joints', geoms' and sites' names (for scenes with others)."""
    sites = ''.join(f'<site name="ir_{n}" pos="{_f(x * MM, y * MM, M.IR_Z_MM * MM)}" size="0.0015" group="4" '
                    f'rgba="1 0 0 0.6"/>' for n, (_, _, (x, y), _d) in M.IR_SENSORS.items())
    skids = ''.join(f'<geom name="skid_{n}" class="mkskid" type="sphere" size="{1.5 * MM:.6g}" '
                    f'pos="{_f(0, y * MM, (1.5 + SKID_GAP_MM) * MM)}"/>' for n, y in (('front', M.BOARD_Y_MM[1] - 6), ('rear', M.BOARD_Y_MM[0] + 4)))
    m = M.MASS_KG - 2 * 0.012
    xml = f'''
    <body name="robot" pos="{_f(start_xy[0] * RC.CELL_MM * MM, start_xy[1] * RC.CELL_MM * MM, 0.0002)}">
      <freejoint name="robot"/>
      <inertial pos="{_f(*(v * MM for v in M.COM_MM))}" mass="{m:.4f}" diaginertia="{_f(*inertia(*M.INERTIA))}"/>
      <geom name="hull" class="mkhull" type="mesh" mesh="mk_hull"/>{skids}
      {parts_xml()}{sites}{wheels_xml()}
    </body>'''
    return re.sub(r'( name| joint)="', rf'\1="{prefix}', xml) if prefix else xml


def scene_xml(maze):
    centre = maze.size * RC.CELL_MM * MM / 2
    return f'''<mujoco model="mmkit_maze">
  <compiler angle="degree" inertiafromgeom="auto"/>
  <option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="10" noslip_iterations="4"/>
  <visual>
    <global offwidth="1920" offheight="1080" azimuth="90" elevation="-55"/>
    <quality shadowsize="4096"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/>
  </visual>
  <default>
    <default class="wall"><geom type="box" group="{WALL_GROUP}" rgba="0.95 0.95 0.95 1" contype="1" conaffinity="2"/></default>
    <default class="wall_top"><geom type="box" group="0" rgba="0.85 0.05 0.05 1" contype="0" conaffinity="0"/></default>
    <default class="post"><geom type="box" group="{WALL_GROUP}" rgba="0.72 0.72 0.75 1" contype="1" conaffinity="2"/></default>
    <default class="post_top"><geom type="box" group="0" rgba="0.45 0.02 0.02 1" contype="0" conaffinity="0"/></default>
    {defaults_xml()}
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.25 0.27 0.3" rgb2="0.05 0.05 0.06" width="256" height="256"/>
    <material name="floor" rgba="0.02 0.02 0.02 1" specular="0.1" shininess="0.1"/>
    {assets_xml()}
  </asset>
  <worldbody>
    <light pos="{_f(centre, centre, 3)}" dir="0 0 -1" diffuse="0.7 0.7 0.7" castshadow="true"/>
    <light pos="{_f(centre - 1, centre - 2, 2)}" dir="0.3 0.6 -0.7" diffuse="0.35 0.35 0.35" castshadow="false"/>
    {maze_xml(maze)}
    {robot_xml()}
    {hand_xml()}
  </worldbody>
  <actuator>
    <motor name="motor_l" joint="wheel_l"/>
    <motor name="motor_r" joint="wheel_r"/>
  </actuator>
</mujoco>'''
