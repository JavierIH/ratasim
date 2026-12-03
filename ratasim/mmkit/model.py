"""The MuJoCo scene with the MMkit: the maze (ratasim/model.py) and the robot drawn from its photo
(external/ported-micromouse/doc/MMKit-micromouse.jpg) and its firmware's sizes (its wheels' 30.9 mm, their 88.9 mm
track: config.py): its green board, its two black steppers back to back on its axle (a white label on them), their
aluminium brackets, its wheels (three black O-rings on a turned aluminium hub), its battery holder with two AA cells
(green and copper, as its photo's), its emitters and receivers, its red and green LEDs, its selector, its skids. Its
collisions: its board's outline up to its steppers' top (walls only), its two tyres as single contact points in
their middles (thin ellipsoids: its turns' steps, STEPS_FOR_360DEG, measured on the real one, give its track from
there), two skids under its board's ends. Its kit's own design is not published: all of this is ours, sized from that photo."""
import math
import re

from .. import config as RC
from ..hand import hand_xml
from ..model import MM, ROBOT_GROUP, WALL_GROUP, _f, maze_xml
from . import config as M

SKID_GAP_MM = 0.3                   # its skids over the floor standing level: it stands on its wheels
GREEN = '0.05 0.42 0.18 1'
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


def assets_xml():
    top = M.MOTOR_SIDE_MM / 2 + M.WHEEL_RADIUS_MM + 1.0
    hull = [(x, y, z) for z in (M.BOARD_Z_MM, top) for x, y in outline()]
    board = [(x, y, z) for z in (M.BOARD_Z_MM, M.BOARD_TOP_MM) for x, y in outline()]
    return (f'<mesh name="mk_hull" vertex="{" ".join(_f(*(c * MM for c in p)) for p in hull)}"/>'
            f'<mesh name="mk_board" vertex="{" ".join(_f(*(c * MM for c in p)) for p in board)}"/>')


def _box(c, half, rgba):
    return f'<geom class="mkpart" type="box" pos="{_f(*(v * MM for v in c))}" size="{_f(*(v * MM for v in half))}" rgba="{rgba}"/>'


def _cyl(a, b, r, rgba):
    return f'<geom class="mkpart" type="cylinder" fromto="{_f(*(v * MM for v in a + b))}" size="{r * MM:.6g}" rgba="{rgba}"/>'


def parts_xml():
    z, s = M.WHEEL_RADIUS_MM, M.MOTOR_SIDE_MM / 2
    inner = M.TRACK_MM / 2 - M.TYRE_W_MM / 2 - 2.0            # its brackets' outer faces
    out = f'<geom class="mkpart" type="mesh" mesh="mk_board" rgba="{GREEN}"/>'
    for sx in (-1, 1):
        out += _box((sx * (inner - 1.5 - 16.0), 0, z), (16.0, s, s), BLACK)                 # a stepper
        out += _box((sx * (inner - 1.0), 0, z), (1.0, 12.0, 13.0), ALU)                    # its bracket
        out += _box((sx * (inner - 1.0), 0, M.BOARD_TOP_MM + 1.0), (1.0, 14.0, 1.0), ALU)
    out += _box((0, 0, z + s + 0.1), (14.0, 7.0, 0.1), WHITE)                               # its label
    # its battery holder ahead of its steppers, two AA cells across
    out += _box((6.0, 31.0, M.BOARD_TOP_MM + 8.0), (27.0, 15.0, 8.0), BLACK)
    for k, (y, rgba) in enumerate(((24.0, '0.1 0.45 0.15 1'), (38.0, '0.1 0.45 0.15 1'))):
        out += _cyl((-19.0, y, M.BOARD_TOP_MM + 10.5), (25.0, y, M.BOARD_TOP_MM + 10.5), 7.25, rgba)
        out += _cyl((25.0, y, M.BOARD_TOP_MM + 10.5), (30.0, y, M.BOARD_TOP_MM + 10.5), 7.25, '0.75 0.45 0.2 1')
    # its sensors: an emitter and a receiver side by side, black, along each axis
    for name, (_, _, (x, y), deg) in M.IR_SENSORS.items():
        a = math.radians(deg)
        d = (math.cos(a), math.sin(a))
        n = (-d[1], d[0])
        for off in (-2.8, 2.8):
            p = (x + n[0] * off - d[0] * 6, y + n[1] * off - d[1] * 6, M.IR_Z_MM)
            q = (x + n[0] * off, y + n[1] * off, M.IR_Z_MM)
            out += _cyl(p, q, 2.5, BLACK)
    out += f'<geom name="led_red" class="mkpart" type="sphere" pos="{_f(30 * MM, 20 * MM, (M.BOARD_TOP_MM + 3) * MM)}" size="0.0025" rgba="0.6 0.05 0.05 1"/>'
    out += f'<geom name="led_green" class="mkpart" type="sphere" pos="{_f(-6 * MM, 14 * MM, (M.BOARD_TOP_MM + 3) * MM)}" size="0.0025" rgba="0.05 0.5 0.1 1"/>'
    out += _box((-30.0, -24.0, M.BOARD_TOP_MM + 1.5), (4.0, 5.0, 1.5), '0.75 0.1 0.1 1')    # its selector
    out += _box((-30.0, -24.0, M.BOARD_TOP_MM + 3.1), (1.0, 1.2, 0.3), WHITE)
    for y in (M.BOARD_Y_MM[0] + 4, M.BOARD_Y_MM[1] - 4):                                    # its skids' pads
        out += _box((0, y, M.BOARD_Z_MM / 2), (6.0, 3.0, M.BOARD_Z_MM / 2 - 0.1), '0.75 0.62 0.42 1')
    return out


def wheels_xml():
    r = M.WHEEL_RADIUS_MM
    w = M.TYRE_W_MM / 2
    out = ''
    for side, sx in (('l', -1), ('r', 1)):
        x = sx * M.TRACK_MM / 2
        grooves = ''.join(_cyl((-w + k * 3.0 + 0.2, 0, 0), (-w + k * 3.0 + 2.8, 0, 0), r, BLACK) for k in range(3))
        out += f'''
      <body name="wheel_{side}" pos="{_f(x * MM, 0, r * MM)}">
        <joint name="wheel_{side}" type="hinge" axis="-1 0 0" armature="{M.ROTOR_INERTIA:.3g}"/>
        <geom name="tire_{side}" class="mktire" type="ellipsoid" size="{_f(1.0 * MM, r * MM, r * MM)}" mass="0.012"/>
        {grooves}{_cyl((-w - 0.2, 0, 0), (w + 0.2, 0, 0), r - 3.0, ALU)}
        {_cyl((sx * (w + 0.2), 0, 0), (sx * (w + 1.0), 0, 0), 2.0, ALU)}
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
