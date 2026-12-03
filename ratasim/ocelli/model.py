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
from ..model import MM, ROBOT_GROUP, WALL_GROUP, _f, maze_xml
from . import cad
from . import config as O

WHITE = '0.93 0.93 0.9 1'           # its printed mounts, its wheels' hubs and gears (its photo)
STEEL = '0.55 0.56 0.6 1'           # its motors' cans
TYRE = '0.06 0.06 0.06 1'
LIPO = '0.6 0.62 0.66 1'            # its battery's silver wrap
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
        out += f'<mesh name="oc_{e["file"][:-4]}" file="{d}/{e["file"]}" scale="{_f(MM, MM, MM)}"/>'
    return out


def _cyl_x(x0, x1, y, z, r, rgba, name=''):
    """A cylinder along x from x0 to x1 (mm)."""
    n = f'name="{name}" ' if name else ''
    return (f'<geom {n}class="ocpart" type="cylinder" fromto="{_f(x0 * MM, y * MM, z * MM, x1 * MM, y * MM, z * MM)}" '
            f'size="{r * MM:.6g}" rgba="{rgba}"/>')


def _box(c, half, rgba):
    return f'<geom class="ocpart" type="box" pos="{_f(*(v * MM for v in c))}" size="{_f(*(v * MM for v in half))}" rgba="{rgba}"/>'


def parts_xml():
    """What its KiCad file does not have: its motors and their pinions, their mounts, its battery, its encoders'
    boards (each by its front wheel's shaft, where its board's J1 and J2 take them)."""
    zm, x0, x1 = O.MOTOR_Z_MM, *O.MOTOR_X_MM
    out = ''
    for s in (-1, 1):
        out += _cyl_x(s * x0, s * x1, 0, zm, 4.0, STEEL)                          # its can, 8 mm across
        out += _cyl_x(s * x1, s * (x1 + 0.8), 0, zm, 3.0, '0.15 0.15 0.15 1')    # its end cap
        out += _cyl_x(s * (x1 + 0.8), s * (O.WHEEL_X_MM - O.TYRE_W_MM / 2 - 0.2), 0, zm, 0.5, STEEL)   # its shaft
        out += _cyl_x(s * (O.WHEEL_X_MM - O.TYRE_W_MM / 2 - 1.5), s * (O.WHEEL_X_MM - O.TYRE_W_MM / 2 - 0.2), 0,
                      zm, 2.25, WHITE)                                           # its pinion (13 teeth, m 0.3)
        # its mount: a printed block on its board holding its motor and its wheels' bearings, screwed from below
        mx = s * (x1 - 2.5)
        out += _box((mx, 0, (O.BOARD_TOP_MM + zm + 4.5) / 2), (2.5, 11.5, (zm + 4.5 - O.BOARD_TOP_MM) / 2), WHITE)
        out += _box((s * 16.0, 7.75, O.BOARD_TOP_MM + 4.0), (0.6, 3.6, 4.0), '0.1 0.1 0.11 1')   # encoder board
    # its battery, a 1S LiPo on its board behind its motors (its photo; its size assumed), its leads red and black
    out += _box((0, -23.0, O.BOARD_TOP_MM + 3.25), (14.0, 9.0, 3.25), LIPO)
    out += _box((0, -23.0, O.BOARD_TOP_MM + 6.52), (13.0, 8.0, 0.02), '0.8 0.82 0.85 1')
    out += _box((-13.8, -16.0, O.BOARD_TOP_MM + 1.0), (0.6, 2.2, 1.0), '0.85 0.85 0.8 1')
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
    r = O.WHEEL_RADIUS_MM
    out = ''
    for name, (sx, sy) in WHEELS.items():
        x, y = sx * O.WHEEL_X_MM, sy * O.WHEEL_Y_MM
        w = O.TYRE_W_MM / 2
        arm = O.ROTOR_INERTIA * O.GEAR ** 2 if sy > 0 else 0.0
        fric = O.MOTOR_FRICTION_NM * O.GEAR / O.GEAR_EFFICIENCY / 2
        out += f'''
      <body name="wheel_{name}" pos="{_f(x * MM, y * MM, r * MM)}">
        <joint name="wheel_{name}" type="hinge" axis="-1 0 0" armature="{arm + 2e-9:.4g}" frictionloss="{fric:.4g}"/>
        <geom name="tire_{name}" class="octire" type="cylinder" fromto="{_f(-w * MM, 0, 0, w * MM, 0, 0)}" size="{r * MM:.6g}" mass="0.0008"/>
        {_cyl_x(-w, w, 0, 0, r, TYRE)}
        {_cyl_x(-w - 0.05, w + 0.05, 0, 0, 4.6, WHITE)}
        {_cyl_x(-sx * w, -sx * (w + 1.2), 0, 0, 6.0, WHITE)}
      </body>'''
    return out


def robot_xml(start_xy=(0.5, 0.5), prefix=''):
    """The robot; with a prefix on its bodies', joints', geoms' and sites' names (for scenes with others)."""
    visual = ''.join(f'<geom class="ocvisual" mesh="oc_{e["file"][:-4]}" rgba="{_f(*e["rgba"])}"/>' for e in _meshes())
    sites = ''.join(f'<site name="ir_{n}" pos="{_f(x * MM, y * MM, O.IR_Z_MM * MM)}" size="0.0015" group="4" '
                    f'rgba="1 0 0 0.6"/>' for n, (_, (x, y), _d) in O.ir_sensors().items())
    skids = ''.join(f'<geom name="skid_{n}" class="ocskid" type="sphere" size="{0.75 * MM:.6g}" '
                    f'pos="{_f(0, y * MM, (O.BOARD_Z_MM + 0.75) * MM)}"/>' for n, y in (('front', 40.0), ('rear', -33.0)))
    m = O.MASS_KG - 4 * 0.0008
    xml = f'''
    <body name="robot" pos="{_f(start_xy[0] * RC.CELL_MM * MM, start_xy[1] * RC.CELL_MM * MM, 0.0002)}">
      <freejoint name="robot"/>
      <inertial pos="{_f(*(v * MM for v in O.COM_MM))}" mass="{m:.4f}" diaginertia="{_f(*O.INERTIA)}"/>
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
