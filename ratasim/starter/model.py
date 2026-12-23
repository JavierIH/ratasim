"""The starter robot assembled from its numbers (config.py): a box, two wheels and two pads for its collisions, and its
drawing in simple shapes, none of which weighs or touches anything. Its frame: x right, y forward, z up, its origin
between its wheels on the axle. To draw it from its 3D model instead, meshes in _drawing's place: ratasim/nezumibot/model.py."""
import math

from ..hand import hand_xml
from ..model import MM, ROBOT_GROUP, WALL_GROUP, _f, inertia, maze_xml, tyre_pairs_xml
from .. import config as C
from . import config as S

BOARD, BATTERY, METAL, BLACK, HUB = ('0.05 0.25 0.12 1', '0.95 0.6 0.1 1', '0.75 0.75 0.78 1', '0.06 0.06 0.07 1',
                                     '0.1 0.45 0.9 1')


def _box(lo, hi):
    """A box's pos and size, from its corners (mm)."""
    return (f'pos="{_f(*((a + b) / 2 * MM for a, b in zip(lo, hi)))}" '
            f'size="{_f(*((b - a) / 2 * MM for a, b in zip(lo, hi)))}"')


def _draw(kind, rgba, place):
    return f'<geom class="drawn" type="{kind}" rgba="{rgba}" {place}/>'


def _drawing():
    """Its chassis's: its board, its motors, its battery, its sensors, its nose."""
    floor, half = -S.WHEEL_RADIUS_MM, S.WIDTH_MM / 2
    under, inner = floor + S.CLEARANCE_MM, S.TRACK_MM / 2 - S.WHEEL_WIDTH_MM / 2 - 1
    r = S.WHEEL_RADIUS_MM + 1.5             # its board is cut around its wheels
    out = [_draw('box', BOARD, _box((-inner, -S.BACK_MM, under), (inner, S.FRONT_MM, under + 2)))]
    for y0, y1 in ((r, S.FRONT_MM), (-S.BACK_MM, -r)):
        if y1 > y0:
            out.append(_draw('box', BOARD, _box((-half, y0, under), (half, y1, under + 1.9))))
    for s in (-1, 1):                       # an N20 and its gearbox, 24 mm, or up to its middle
        a, b = sorted((s * inner, s * max(inner - 24, 1)))
        out.append(_draw('box', METAL, _box((a, -6, -5), (b, 6, 5))))
    out.append(_draw('box', BATTERY, _box((-inner * 0.6, -S.BACK_MM + 3, 6), (inner * 0.6, S.FRONT_MM * 0.3, 16))))
    for (x, y, z), deg in S.IR_SENSORS.values():
        a = math.radians(deg)
        out.append(_draw('box', BLACK, f'pos="{_f((x - 3 * math.cos(a)) * MM, (y - 3 * math.sin(a)) * MM, z * MM)}" '
                                       f'size="{_f(3 * MM, 4 * MM, 4 * MM)}" euler="0 0 {deg:g}"'))
    out.append(_draw('box', HUB, _box((-4, S.FRONT_MM - 5, under + 2), (4, S.FRONT_MM, under + 5))))    # its front
    return ''.join(out)


def robot_xml():
    floor, half = -S.WHEEL_RADIUS_MM, S.WIDTH_MM / 2
    under = floor + S.CLEARANCE_MM
    r, w = S.WHEEL_RADIUS_MM * MM, S.WHEEL_WIDTH_MM / 2 * MM
    hull = _box((-half, -S.BACK_MM, under), (half, S.FRONT_MM, floor + S.TOP_MM))
    skids = ''.join(f'<geom name="skid_{n}" class="skid" {_box((-x / 2, y0, floor), (x / 2, y1, under))}/>'
                    for n, (x, y0, y1) in S.SKIDS_MM.items())
    sites = ''.join(f'<site name="ir_{n}" pos="{_f(*(v * MM for v in xyz))}" size="0.0015" group="4" rgba="1 0 0 0.6"/>'
                    for n, (xyz, _) in S.IR_SENSORS.items())
    wheels = ''.join(f'''
      <body name="wheel_{side}" pos="{_f(s * S.TRACK_MM / 2 * MM, 0, 0)}">
        <joint name="wheel_{side}" type="hinge" axis="-1 0 0" armature="{S.MOTOR_ROTOR_INERTIA * S.GEAR ** 2:.3g}"/>
        <geom name="tire_{side}" class="tire" type="cylinder" size="{_f(r, w)}" euler="0 90 0" mass="{S.WHEEL_MASS_KG}"/>
        {_draw('cylinder', BLACK, f'size="{_f(r, w)}" euler="0 90 0"')}
        {_draw('cylinder', HUB, f'size="{_f(r * 0.72, w + 0.3 * MM)}" euler="0 90 0"')}
        {_draw('box', METAL, f'size="{_f(w + 0.6 * MM, 1.2 * MM, r * 0.65)}"')}
      </body>''' for side, s in (('l', -1), ('r', 1)))
    start = C.CELL_MM / 2 * MM
    return f'''
    <body name="robot" pos="{_f(start, start, r)}">
      <freejoint name="robot"/>
      <inertial pos="{_f(*(v * MM for v in S.COM_MM))}" mass="{S.MASS_KG - 2 * S.WHEEL_MASS_KG:.4f}" diaginertia="{_f(*inertia(*S.INERTIA_KG_M2))}"/>
      <geom name="hull" class="hull" {hull}/>
      {skids}{_drawing()}{sites}{wheels}
    </body>'''


def scene_xml(maze):
    """The maze with the robot in its start cell."""
    centre = maze.size * C.CELL_MM * MM / 2
    return f'''<mujoco model="starter_maze">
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
    <default class="drawn"><geom group="{ROBOT_GROUP}" contype="0" conaffinity="0" mass="0"/></default>
    <default class="hull"><geom type="box" group="3" contype="2" conaffinity="1" rgba="0 0 1 0.1" mass="0" friction="0.3"/></default>
    <default class="skid"><geom type="box" group="3" contype="2" conaffinity="1" rgba="0 0 1 0.3" mass="0" friction="0.05 0.001 0.0001"/></default>
    <default class="tire"><geom group="3" contype="2" conaffinity="1" rgba="0 0 0 0.3" condim="3" solref="0.004 1" friction="{S.TIRE_FRICTION} 0.005 0.0001"/></default>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.25 0.27 0.3" rgb2="0.05 0.05 0.06" width="256" height="256"/>
    <material name="floor" rgba="0.02 0.02 0.02 1" specular="0.1" shininess="0.1"/>
  </asset>
  <worldbody>
    <light pos="{_f(centre, centre, 3)}" dir="0 0 -1" diffuse="0.7 0.7 0.7" castshadow="true"/>
    <light pos="{_f(centre - 1, centre - 2, 2)}" dir="0.3 0.6 -0.7" diffuse="0.35 0.35 0.35" castshadow="false"/>
    {maze_xml(maze)}
    {robot_xml()}
    {hand_xml()}
  </worldbody>
  {tyre_pairs_xml(S.TIRE_FRICTION, S.TYRE_CREEP)}
  <actuator>
    <motor name="motor_l" joint="wheel_l"/>
    <motor name="motor_r" joint="wheel_r"/>
  </actuator>
</mujoco>'''
