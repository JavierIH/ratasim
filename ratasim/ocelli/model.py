"""The MuJoCo scene with Ocelli: the maze (ratasim/model.py) and the robot: its board and its parts from its KiCad file
(cad.py); its motors, their mounts, its four wheels and their gears, its battery, its encoders' boards drawn from its
maker's blog (part 4: its motors across it over its board, a 13-tooth pinion between two 38-tooth wheels on each side,
7.75 mm from each) and its photo. Its collisions: its board's outline from its bottom up to its motors' top (walls
only), its four tyres, and two skids under its board's ends (1.5 mm over the floor: its nose dips when it brakes).
On each side its two wheels turn as one (an equality: its pinion drives both); its motor drives the front one, whose
shaft carries its encoder's magnet."""
import json
import os
import re

from .. import config as RC
from ..hand import hand_xml
import math

from ..model import MM, ROBOT_GROUP, WALL_GROUP, _f, inertia, maze_xml, wire_xml
from . import cad
from . import config as O

WHITE = '0.93 0.93 0.9 1'           # its printed mounts (DMM nylon), its wheels' hubs and gears (its photo)
STEEL = '0.56 0.57 0.6 1'          # its motors' cans
BRASS = '0.78 0.62 0.3 1'           # its motors' front flanges (its photo: a gold ring at each mount)
TYRE = '0.11 0.11 0.11 1'
LIPO = '0.6 0.62 0.66 1'            # its battery's silver pouch
LIPO_LABEL = '0.74 0.76 0.79 1'
RED, BLACK = '0.8 0.08 0.06 1', '0.05 0.05 0.05 1'
# Its gears (its blog's drawing): module 0.3, a 13-tooth pinion (pitch 3.9 mm) between two 38-tooth wheels (11.4 mm)
MODULE = 0.3
GEAR_X_MM = (O.WHEEL_X_MM - O.TYRE_W_MM / 2 - 1.6, O.WHEEL_X_MM - O.TYRE_W_MM / 2 - 0.1)   # its gears' faces
MOUNT_X_MM = (O.MOTOR_X_MM[1] + 1.1, GEAR_X_MM[0] - 0.2)                                  # its mounts' faces
WHEELS = {'l': (-1, 1), 'l2': (-1, -1), 'r': (1, 1), 'r2': (1, -1)}      # side (x), ahead or behind (y); the
                                                                            # front ones driven (as Bulebule's names)


def _meshes():
    return json.load(open(os.path.join(cad.ensure(), 'manifest.json')))


def defaults_xml():
    return (f'<default class="ocvisual"><geom type="mesh" group="{ROBOT_GROUP}" contype="0" conaffinity="0" mass="0"/></default>'
            f'<default class="ocpart"><geom group="{ROBOT_GROUP}" contype="0" conaffinity="0" mass="0"/></default>'
            '<default class="ochull"><geom group="3" contype="2" conaffinity="0" rgba="0 0 1 0.1" mass="0" friction="0.3"/></default>'
            '<default class="ocskid"><geom group="3" contype="2" conaffinity="1" rgba="0 0 1 0.3" mass="0" friction="0.1 0.001 0.0001" solref="0.01 3"/></default>'
            f'<default class="octire"><geom group="3" contype="2" conaffinity="1" rgba="0 0 0 0.3" friction="{O.TYRE_FRICTION} 0.005 0.0001" condim="3" solref="0.004 1"/></default>')


def hull_mesh_xml():
    """Its collision hull against the walls: its board's outline from its bottom up to its motors' top."""
    pts = [(x, y, z) for z in (O.BOARD_Z_MM, O.MOTOR_Z_MM + 4.0) for x, y in cad.outline()]
    return f'<mesh name="oc_hull" vertex="{" ".join(_f(*(c * MM for c in p)) for p in pts)}"/>'


def assets_xml():
    d = cad.ensure()
    out = hull_mesh_xml()
    for e in _meshes():
        shell = ' inertia="shell"' if 'texture' in e else ''         # a face: no volume
        out += f'<mesh name="oc_{e["file"][:-4]}" file="{d}/{e["file"]}" scale="{_f(MM, MM, MM)}"{shell}/>'
        if 'texture' in e:                  # its board's top face (cad.board_top)
            n = f'oc_{e["texture"][:-4]}'
            out += (f'<texture name="{n}" type="2d" file="{d}/{e["texture"]}"/>'
                    f'<material name="{n}" texture="{n}" specular="0.35" shininess="0.5" reflectance="0.02"/>')
    return out


def _cyl_x(x0, x1, y, z, r, rgba, name=''):
    """A cylinder along x from x0 to x1 (mm)."""
    n = f'name="{name}" ' if name else ''
    return (f'<geom {n}class="ocpart" type="cylinder" fromto="{_f(x0 * MM, y * MM, z * MM, x1 * MM, y * MM, z * MM)}" '
            f'size="{r * MM:.6g}" rgba="{rgba}"/>')


def _box(c, half, rgba):
    return f'<geom class="ocpart" type="box" pos="{_f(*(v * MM for v in c))}" size="{_f(*(v * MM for v in half))}" rgba="{rgba}"/>'


def _gear(x0, x1, y, z, teeth, rgba, phase=0.0):
    """A spur gear (module 0.3) along x from x0 to x1 (mm), its axis at (y, z): its body at its root, its teeth."""
    rp = MODULE * teeth / 2
    root, tip = rp - 1.25 * MODULE, rp + MODULE
    xc, hx = (x0 + x1) / 2, abs(x1 - x0) / 2
    out = _cyl_x(x0, x1, y, z, root, rgba)
    for k in range(teeth):
        t = phase + 360.0 * k / teeth
        a = math.radians(t)
        rm = (root + tip) / 2
        out += (f'<geom class="ocpart" type="box" pos="{_f(xc * MM, (y + rm * math.cos(a)) * MM, (z + rm * math.sin(a)) * MM)}" '
                f'euler="{t - 90:.2f} 0 0" size="{_f(hx * MM, 0.42 * MODULE * math.pi / 2 * MM, (tip - root) / 2 * MM)}" '
                f'rgba="{rgba}"/>')
    return out


def _mount(s):
    """Its printed mount on a side (its blog's CAD, part 4): a lobe round each wheel's bearing and one round its
    motor, joined, between its motor and its gears; a tab ahead, screwed to its board."""
    x0, x1 = s * MOUNT_X_MM[0], s * MOUNT_X_MM[1]
    zw, zm = O.WHEEL_RADIUS_MM, O.MOTOR_Z_MM
    out = _cyl_x(x0, x1, 0, zm, 4.7, WHITE)
    for y in (-O.WHEEL_Y_MM, O.WHEEL_Y_MM):
        out += _cyl_x(x0, x1, y, zw, 3.9, WHITE)
        out += _cyl_x(x1, x1 + s * 0.15, y, zw, 1.2, '0.55 0.55 0.57 1')          # its bearing
    xc, hx = (x0 + x1) / 2, abs(x1 - x0) / 2
    out += _box((xc, 0, (O.BOARD_TOP_MM + zw + 1.0) / 2), (hx, O.WHEEL_Y_MM, (zw + 1.0 - O.BOARD_TOP_MM) / 2), WHITE)
    # its tab ahead of its front lobe, on its board, and its screw
    ty = O.WHEEL_Y_MM + 3.9 + 1.6
    out += _box((xc, ty, O.BOARD_TOP_MM + 1.0), (hx, 2.0, 1.0), WHITE)
    out += _cyl_z(xc, ty + 0.3, O.BOARD_TOP_MM + 2.0, O.BOARD_TOP_MM + 2.5, 1.0, '0.62 0.63 0.66 1')
    return out


def _cyl_z(x, y, z0, z1, r, rgba):
    return (f'<geom class="ocpart" type="cylinder" fromto="{_f(x * MM, y * MM, z0 * MM, x * MM, y * MM, z1 * MM)}" '
            f'size="{r * MM:.6g}" rgba="{rgba}"/>')


def _motor(s):
    """A Faulhaber 0816K003SR across its board from its centre line out: its can, its black end cap and terminals
    at the centre, its brass flange, its shaft through its mount to its pinion."""
    zm, x0, x1 = O.MOTOR_Z_MM, *O.MOTOR_X_MM
    out = _cyl_x(s * x0, s * (x1 - 0.8), 0, zm, 4.0, STEEL)                        # its can, 8 mm across
    out += _cyl_x(s * (x1 - 0.8), s * x1, 0, zm, 3.6, STEEL)
    out += _cyl_x(s * x1, s * (x1 + 1.1), 0, zm, 3.0, BRASS)                     # its flange
    out += _cyl_x(s * (x0 - 0.9), s * x0, 0, zm, 3.85, '0.12 0.12 0.13 1')       # its end cap
    for y, rgba in ((1.4, RED), (-1.4, BLACK)):                                   # its terminals and their leads
        out += _box((s * (x0 - 1.15), y, zm + 1.6), (0.25, 0.35, 0.9), '0.8 0.65 0.35 1')
        out += wire_xml([(s * (x0 - 1.3), y, zm + 2.4), (s * (x0 - 2.2), y * 1.4, zm + 3.5),
                         (s * (x0 - 2.0), y * 2.2, O.BOARD_TOP_MM + 2.5), (s * (x0 + 0.5), y * 2.6, O.BOARD_TOP_MM + 0.3)],
                        0.25, rgba, 'ocpart', n=8)
    out += _cyl_x(s * (x1 + 1.1), s * GEAR_X_MM[1], 0, zm, 0.5, STEEL)           # its shaft
    out += _gear(s * GEAR_X_MM[0], s * GEAR_X_MM[1], 0, zm, 13, WHITE)          # its pinion
    return out


def _battery():
    """Its 1S LiPo (its photo: a silver pouch about 28 x 23 x 7 mm on its rear half, across it), its leads,
    red and black, to its connector at BT1."""
    cx, cy, a = 0.0, -19.0, 0.0
    z0, h = O.BOARD_TOP_MM + 2.4, 7.0
    rot = f'euler="0 0 {a}"'
    out = (f'<geom class="ocpart" type="box" pos="{_f(cx * MM, cy * MM, (z0 + h / 2) * MM)}" {rot} '
           f'size="{_f(13.5 * MM, 11.0 * MM, (h / 2 - 0.6) * MM)}" rgba="{LIPO}"/>')
    out += (f'<geom class="ocpart" type="box" pos="{_f(cx * MM, cy * MM, (z0 + h / 2) * MM)}" {rot} '
            f'size="{_f(13.0 * MM, 10.5 * MM, h / 2 * MM)}" rgba="{LIPO}"/>')                    # its pouch's edges
    out += (f'<geom class="ocpart" type="box" pos="{_f(cx * MM, cy * MM, (z0 + h + 0.02) * MM)}" {rot} '
            f'size="{_f(10.0 * MM, 8.5 * MM, 0.02 * MM)}" rgba="{LIPO_LABEL}"/>')
    # its sealed end (left) and its leads to BT1
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    ex, ey = cx - 14.5 * ca, cy - 14.5 * sa
    out += (f'<geom class="ocpart" type="box" pos="{_f(ex * MM, ey * MM, (z0 + h / 2) * MM)}" {rot} '
            f'size="{_f(1.2 * MM, 9.5 * MM, 0.5 * MM)}" rgba="{LIPO}"/>')
    (bx, by), = [O.to_robot(x, y)[:2] for x, y, _r in O.footprints(('BT1',)).values()]
    out += _box((bx, by, O.BOARD_TOP_MM + 1.6), (2.0, 3.0, 1.6), '0.93 0.92 0.86 1')     # its JST plug
    for k, rgba in ((-1, RED), (1, BLACK)):
        sx, sy = ex - 1.2 * ca - 2.0 * k * sa, ey - 1.2 * sa + 2.0 * k * ca
        out += wire_xml([(sx, sy, z0 + h / 2), (sx - 4.0, sy + 1.0 + k, z0 + h + 1.0), (bx + 4.0, by + 2.0 * k, O.BOARD_TOP_MM + 6.0),
                         (bx + 1.8, by + 0.8 * k, O.BOARD_TOP_MM + 1.8)], 0.45, rgba, 'ocpart')
    return out


def parts_xml():
    """What its KiCad file does not have: its motors and their pinions, their mounts, its battery, its encoders'
    boards (each by its front wheel's shaft, where its board's J1 and J2 take them)."""
    out = ''
    for s in (-1, 1):
        out += _motor(s) + _mount(s)
        # its encoder's board on its mount's inner face, facing its front wheel's shaft (its magnet)
        out += _box((s * (MOUNT_X_MM[0] - 0.35), O.WHEEL_Y_MM, O.WHEEL_RADIUS_MM), (0.35, 3.4, 3.4), '0.1 0.1 0.11 1')
        out += _box((s * (MOUNT_X_MM[0] - 0.75), O.WHEEL_Y_MM, O.WHEEL_RADIUS_MM), (0.05, 1.2, 1.2), '0.16 0.16 0.17 1')
    out += _battery()
    # its parts with no 3D model in its KiCad file: its phototransistors (ST-1KL3A, black, beside each emitter), its
    # switches (TVAF06: a black button on a steel body) and its power switch
    for ref, (x, y, rot) in O.footprints(('Q2', 'Q4', 'Q6', 'Q8')).items():
        out += O.part_cylinder(x, y, rot, 1.4, 1.27, (1.0, 5.5), O.BOARD_TOP_MM + 1.6)
    for ref, (x, y, rot) in O.footprints(('SW2', 'SW3', 'SW4', 'SW5', 'SW6')).items():
        rx, ry = O.to_robot(x, y)
        out += _box((rx, ry, O.BOARD_TOP_MM + 0.75), (1.8, 1.8, 0.75), '0.7 0.7 0.72 1')
        out += _box((rx, ry, O.BOARD_TOP_MM + 1.75), (0.8, 0.8, 0.25), '0.1 0.1 0.1 1')
    for ref, (x, y, rot) in O.footprints(('SW1',)).items():
        rx, ry = O.to_robot(x, y)
        out += _box((rx, ry, O.BOARD_TOP_MM + 0.75), (1.5, 3.5, 0.75), '0.7 0.7 0.72 1')
        out += _box((rx - 1.8, ry, O.BOARD_TOP_MM + 0.75), (0.6, 0.6, 0.6), '0.1 0.1 0.1 1')
    return out


def wheels_xml():
    """Its four wheels: its tyre (the HM-StarterKit's), its white hub, its 38-tooth gear on its inner side; they
    turn with it."""
    r = O.WHEEL_RADIUS_MM
    out = ''
    for name, (sx, sy) in WHEELS.items():
        x, y = sx * O.WHEEL_X_MM, sy * O.WHEEL_Y_MM
        w = O.TYRE_W_MM / 2
        arm = O.ROTOR_INERTIA * O.GEAR ** 2 if sy > 0 else 0.0
        fric = O.MOTOR_FRICTION_NM * O.GEAR / O.GEAR_EFFICIENCY / 2
        g0, g1 = -sx * (O.WHEEL_X_MM - GEAR_X_MM[0]), -sx * (O.WHEEL_X_MM - GEAR_X_MM[1])
        out += f'''
      <body name="wheel_{name}" pos="{_f(x * MM, y * MM, r * MM)}">
        <joint name="wheel_{name}" type="hinge" axis="-1 0 0" armature="{arm + 2e-9:.4g}" frictionloss="{fric:.4g}"/>
        <geom name="tire_{name}" class="octire" type="cylinder" fromto="{_f(-w * MM, 0, 0, w * MM, 0, 0)}" size="{r * MM:.6g}" mass="0.0008"/>
        {_cyl_x(-w + 0.3, w - 0.3, 0, 0, r, TYRE)}{_cyl_x(-w, w, 0, 0, r - 0.35, TYRE)}
        {_cyl_x(-w - 0.05, w + 0.05, 0, 0, 4.6, WHITE)}
        {_cyl_x(sx * (w + 0.05), sx * (w + 0.1), 0, 0, 3.2, '0.85 0.85 0.82 1')}{_cyl_x(sx * (w + 0.1), sx * (w + 0.15), 0, 0, 0.8, '0.2 0.2 0.2 1')}
        {_cyl_x(-sx * w, g1, 0, 0, 3.0, WHITE)}{_gear(g0, g1, 0, 0, 38, WHITE, phase=4.7 * (sy > 0))}
      </body>'''
    return out


def robot_xml(start_xy=(0.5, 0.5), prefix=''):
    """The robot; with a prefix on its bodies', joints', geoms' and sites' names (for scenes with others)."""
    visual = ''.join(f'<geom class="ocvisual" mesh="oc_{e["file"][:-4]}" '
                     + (f'material="oc_{e["texture"][:-4]}"/>' if 'texture' in e else f'rgba="{_f(*e["rgba"])}"/>')
                     for e in _meshes())
    sites = ''.join(f'<site name="ir_{n}" pos="{_f(x * MM, y * MM, O.IR_Z_MM * MM)}" size="0.0015" group="4" '
                    f'rgba="1 0 0 0.6"/>' for n, (_, (x, y), _d) in O.ir_sensors().items())
    skids = ''.join(f'<geom name="skid_{n}" class="ocskid" type="sphere" size="{0.75 * MM:.6g}" '
                    f'pos="{_f(0, y * MM, (O.BOARD_Z_MM + 0.75) * MM)}"/>' for n, y in (('front', 40.0), ('rear', -33.0)))
    m = O.MASS_KG - 4 * 0.0008
    xml = f'''
    <body name="robot" pos="{_f(start_xy[0] * RC.CELL_MM * MM, start_xy[1] * RC.CELL_MM * MM, 0.0002)}">
      <freejoint name="robot"/>
      <inertial pos="{_f(*(v * MM for v in O.COM_MM))}" mass="{m:.4f}" diaginertia="{_f(*inertia(*O.INERTIA))}"/>
      <geom name="hull" class="ochull" type="mesh" mesh="oc_hull"/>{skids}
      {visual}{parts_xml()}{sites}{wheels_xml()}
    </body>'''
    return re.sub(r'( name| joint)="', rf'\1="{prefix}', xml) if prefix else xml


def equality_xml(prefix=''):
    """Each side's rear wheel turning as its front one: one pinion drives both."""
    return ''.join(f'<joint joint1="{prefix}wheel_{s}" joint2="{prefix}wheel_{s}2" polycoef="0 1 0 0 0"/>' for s in 'lr')


def scene_xml(maze):
    centre = maze.size * RC.CELL_MM * MM / 2
    return f'''<mujoco model="ocelli_maze">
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
  <equality>{equality_xml()}</equality>
  <actuator>
    <motor name="motor_l" joint="wheel_l"/>
    <motor name="motor_r" joint="wheel_r"/>
  </actuator>
</mujoco>'''
