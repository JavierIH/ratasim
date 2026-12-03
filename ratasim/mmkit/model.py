"""The MuJoCo scene with the MMkit: the maze (ratasim/model.py) and the robot drawn from its photo
(external/ported-micromouse/doc/MMKit-micromouse.jpg) and its firmware's sizes (its wheels' 30.9 mm, their 88.9 mm
track: config.py): its green board, its two black steppers back to back on its axle (a white label on them), their
aluminium brackets, its wheels (three black O-rings on a turned aluminium hub), its battery holder with two AA cells
(green and copper, as its photo's), its emitters and receivers, its red and green LEDs, its selector, its skids. Its
collisions: its board's outline up to its steppers' top (walls only), its two tyres as single contact points in
their middles (thin ellipsoids: its turns' steps, STEPS_FOR_360DEG, measured on the real one, give its track from
there), two skids under its board's ends. Its kit's own design is not published: all of this is ours, sized from that photo."""
import math
import os
import re

from .. import config as RC
from ..hand import hand_xml
from ..model import MM, ROBOT_GROUP, WALL_GROUP, _f, maze_xml, torus_mesh_xml, wire_xml
from . import config as M

ART = os.path.join(M.BUILD, 'art')        # its board's texture and face, its label (made by ensure_art)

SKID_GAP_MM = 0.3                   # its skids over the floor standing level: it stands on its wheels
GREEN = '0.05 0.42 0.18 1'
COPPER = '0.55 0.33 0.17 1'
STEEL = '0.72 0.72 0.74 1'
BLACK = '0.07 0.07 0.08 1'
ALU = '0.6 0.61 0.63 1'
WHITE = '0.93 0.93 0.92 1'


def outline():
    """Its board's outline (robot frame, mm, counter-clockwise): a square tail, cut corners, a round nose."""
    y0, y1 = M.BOARD_Y_MM
    h = M.BOARD_W_MM / 2
    pts = [(-h + 6, y0), (h - 6, y0), (h, y0 + 6)]
    cy = y1 - h                                     # its nose: a half circle across its width
    for k in range(0, 19):
        a = math.radians(k * 10)
        pts.append((h * math.cos(a), cy + h * math.sin(a)))
    pts.append((-h, y0 + 6))
    return pts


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
    for tx, ty in ((-14, 52), (14, 52), (-28, 44), (28, 44), (-30, -24), (-22, -30), (-8, -36), (24, -30),
                   (30, 20), (-6, 14), (20, -14), (-24, 8)):
        for j in range(3):
            sx, sy = 14 + rng.uniform(-4, 4), 12 + rng.uniform(-4, 4)
            mid = (sx + (tx - sx) * 0.5 + j, sy + j * 0.9)
            track([(sx, sy), mid, (tx + j * 0.9, mid[1] + (ty - mid[1]) * 0.6), (tx + j * 0.9, ty)])
    for _ in range(40):                       # its vias
        pad(rng.uniform(-30, 30), rng.uniform(-38, 48), 0.45, 0.2)
    # its edge: a silkscreen line along it
    pts = [px(*p) for p in outline()]
    d.line(pts + pts[:1], fill=SILK, width=max(1, int(0.3 * k)))
    # its parts' pads and outlines
    rect(-34, -29, -26, -19)                                      # its selector
    text('SRCH', -36.5, -24, 2.2, 90)
    rect(-24, -40, -16, -32)                                      # its button
    for cx in (-22.0, -8.0):                                      # its steppers' connectors
        rect(cx - 6.8, -37.5, cx + 6.8, -31.0)
        for i in range(4):
            pad(cx - 3.75 + 2.5 * i, -35.2, 0.75)
    rect(6, 4, 20, 18)                                            # its ATmega32U4
    for cx, cy in ((-28, 30), (30, -6)):                          # its drivers
        rect(cx - 3, cy - 3, cx + 3, cy + 3)
    for x, y in ((24, 13), (-6, 14)):                              # its LEDs
        d.ellipse((*px(x - 3, y + 3), *px(x + 3, y - 3)), outline=SILK, width=max(1, int(0.25 * k)))
        pad(x - 1.27, y, 0.8)
        pad(x + 1.27, y, 0.8)
        text('+', x - 4, y, 2.0)
    for gx in range(4):                                           # its test points' grid
        for gy in range(3):
            pad(22 + 2.54 * gx, -24 + 2.54 * gy, 0.75)
    rect(6, 46, 28, 53, 0.3, fill=SILK)                           # its Info box
    text('Info:', 10.5, 49.5, 2.4)
    d.rectangle((*px(14.5, 50.5), *px(27, 48.5)), fill=MASK)
    text('MMkit', 0, -40, 3.0)
    text('UTAD', -10, 44, 2.2)
    for name, (_, _, (x, y), deg) in M.IR_SENSORS.items():       # its sensors' pads
        a = math.radians(deg)
        n = (-math.sin(a), math.cos(a))
        for off in (-2.8, 2.8):
            pad(x + n[0] * off - math.cos(a) * 4, y + n[1] * off - math.sin(a) * 4, 0.8)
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
    poly = outline()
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
    board = [(x, y, z) for z in (M.BOARD_Z_MM, M.BOARD_TOP_MM - 0.01) for x, y in outline()]
    d = ensure_art()
    out = (f'<mesh name="mk_hull" vertex="{" ".join(_f(*(c * MM for c in p)) for p in hull)}"/>'
           f'<mesh name="mk_board" vertex="{" ".join(_f(*(c * MM for c in p)) for p in board)}"/>')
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
    """A hex bolt's head (its photo: the brackets' and the holder's) on a washer."""
    return _cyl((x, y, z), (x, y, z + 0.4), 2.6, STEEL) + _cyl((x, y, z + 0.4), (x, y, z + 2.0), 2.2, '0.66 0.66 0.68 1')


def _led(name, x, y, rgba):
    """A 5 mm LED, standing."""
    z = M.BOARD_TOP_MM
    return (_cyl((x, y, z), (x, y, z + 1.0), 2.9, rgba) + _cyl((x, y, z + 1.0), (x, y, z + 6.0), 2.5, rgba)
            + f'<geom name="{name}" class="mkpart" type="sphere" pos="{_f(x * MM, y * MM, (z + 6.0) * MM)}" '
              f'size="{2.5 * MM:.6g}" rgba="{rgba}"/>')


def parts_xml():
    z, s = M.WHEEL_RADIUS_MM, M.MOTOR_SIDE_MM / 2
    top = M.BOARD_TOP_MM
    inner = M.TRACK_MM / 2 - M.TYRE_W_MM / 2 - 2.0            # its brackets' outer faces
    out = (f'<geom class="mkpart" type="mesh" mesh="mk_board" rgba="{GREEN}"/>'
           f'<geom class="mkpart" type="mesh" mesh="mk_board_top" material="mk_board_top"/>')
    for sx in (-1, 1):
        mx = sx * (inner - 1.5 - 16.0)
        out += _box((mx, 0, z), (16.0, s - 0.3, s - 0.3), '0.13 0.13 0.14 1')               # a stepper: its caps
        out += _box((mx - sx * 2.0, 0, z), (9.0, s, s), BLACK)                              # its laminations' stack
        for k in range(-4, 5):
            out += _box((mx - sx * 2.0 + 2.0 * k, 0, z), (0.15, s + 0.04, s + 0.04), '0.1 0.1 0.11 1')
        out += _box((sx * (inner - 1.0), 0, z), (1.0, 12.0, 13.0), ALU)                    # its bracket
        out += _box((sx * (inner - 1.0), 0, z + 13.0 - 2.0), (1.0, 8.0, 2.0), ALU)
        out += _box((sx * (inner - 5.0), 0, top + 0.75), (4.0, 14.0, 0.75), ALU)          # its foot
        for y in (-10.0, 10.0):
            out += _bolt(sx * (inner - 5.0), y, top + 1.5)
            out += _cyl((sx * inner, y * 0.75, z + y * 0.75), (sx * (inner + 0.8), y * 0.75, z + y * 0.75), 1.6, STEEL)
    out += '<geom class="mkpart" type="mesh" mesh="mk_label" material="mk_label"/>'          # its label
    # its steppers' leads (black, green, blue, red), from between them to their connectors at its tail
    for k, cx in enumerate((-22.0, -8.0)):
        sx = -1 if k == 0 else 1
        out += _box((cx, -34.25, top + 3.5), (6.25, 2.9, 3.5), '0.93 0.92 0.88 1')         # a JST-XH, 4 pins
        for i, rgba in enumerate(('0.06 0.06 0.06 1', '0.1 0.62 0.3 1', '0.12 0.3 0.85 1', '0.86 0.1 0.25 1')):
            dx = 0.85 * (i - 1.5)
            out += wire_xml([(sx * 2.5 + dx, -6.0, z + s), (sx * 6.0 + dx, -3.0 + 4 * k, z + s + 16.0),
                             (cx + 10.0 * sx + dx, -20.0, z + s + 14.0), (cx + 2.5 * (i - 1.5), -33.0, top + 9.0),
                             (cx + 2.5 * (i - 1.5), -34.0, top + 7.0)], 0.5, rgba, 'mkpart', n=18)
    # its ATmega32U4 (TQFP-44) and its drivers
    out += _box((13.0, 11.0, top + 0.6), (5.0, 5.0, 0.6), '0.09 0.09 0.1 1')
    for c in ((-28.0, 30.0), (30.0, -6.0)):
        out += _box((*c, top + 0.45), (2.5, 2.5, 0.45), '0.09 0.09 0.1 1')
    # its battery holder ahead of its steppers, two AA cells across: a black tray, its springs, its cells
    hz = top + 1.0
    out += _box((6.0, 31.0, hz), (27.0, 15.0, 1.0), BLACK)
    for y in (16.5, 45.5):
        out += _box((6.0, y, hz + 5.5), (27.0, 0.6, 5.5), BLACK)
    for x in (-20.5, 32.5):
        out += _box((x, 31.0, hz + 7.0), (0.6, 15.0, 7.0), BLACK)
    for k, y in enumerate((24.0, 38.0)):
        cz = hz + 1.0 + 7.25
        neg, pos = (-19.5, 31.0) if k == 0 else (31.5, -19.0)       # one each way, as its photo's
        mid = neg + (pos - neg) * 0.62
        out += _cyl((neg, y, cz), (mid, y, cz), 7.2, '0.1 0.45 0.15 1')
        out += _cyl((mid, y, cz), (pos, y, cz), 7.25, COPPER)
        nub = pos + (1.0 if pos > neg else -1.0)
        out += _cyl((pos, y, cz), (nub, y, cz), 2.6, STEEL)
        out += _cyl((neg, y, cz), (neg - (0.3 if pos > neg else -0.3), y, cz), 6.0, STEEL)
    for x in (-14.0, 26.0):
        out += _bolt(x, 31.0, hz + 1.0)
    # its sensors: an emitter and a receiver side by side, black, along each axis
    for name, (_, _, (x, y), deg) in M.IR_SENSORS.items():
        a = math.radians(deg)
        d = (math.cos(a), math.sin(a))
        n = (-d[1], d[0])
        for off in (-2.8, 2.8):
            p = (x + n[0] * off - d[0] * 6, y + n[1] * off - d[1] * 6, M.IR_Z_MM)
            q = (x + n[0] * off, y + n[1] * off, M.IR_Z_MM)
            out += _cyl(p, q, 2.5, BLACK)
            out += f'<geom class="mkpart" type="sphere" pos="{_f(*(v * MM for v in q))}" size="{2.4 * MM:.6g}" rgba="0.12 0.1 0.14 1"/>'
    out += _led('led_red', 24.0, 13.0, '0.85 0.08 0.06 1')
    out += _led('led_green', -6.0, 14.0, '0.12 0.72 0.22 1')
    out += _box((-30.0, -24.0, top + 1.5), (3.0, 4.5, 1.5), '0.8 0.1 0.1 1')               # its selector
    for y in (-26.0, -22.0):
        out += _box((-29.2, y, top + 3.1), (1.0, 0.9, 0.3), WHITE)
    out += _box((-20.0, -36.0, top + 1.6), (3.0, 3.0, 1.6), '0.2 0.2 0.22 1')              # its button
    out += _cyl((-20.0, -36.0, top + 3.2), (-20.0, -36.0, top + 4.2), 1.75, '0.55 0.4 0.3 1')
    for y in (M.BOARD_Y_MM[0] + 4, M.BOARD_Y_MM[1] - 4):                                    # its skids' pads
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
                    f'pos="{_f(0, y * MM, (1.5 + SKID_GAP_MM) * MM)}"/>' for n, y in (('front', M.BOARD_Y_MM[1] - 4), ('rear', M.BOARD_Y_MM[0] + 4)))
    m = M.MASS_KG - 2 * 0.012
    xml = f'''
    <body name="robot" pos="{_f(start_xy[0] * RC.CELL_MM * MM, start_xy[1] * RC.CELL_MM * MM, 0.0002)}">
      <freejoint name="robot"/>
      <inertial pos="{_f(*(v * MM for v in M.COM_MM))}" mass="{m:.4f}" diaginertia="{_f(*M.INERTIA)}"/>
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
