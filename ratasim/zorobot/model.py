"""The MuJoCo scene with ZoroBot3: the same maze as Ratatron's (sim/model.py) and the robot from its Onshape assembly
(zorobot/cad.py: every part's mesh, merged per body and colour); simple shapes for its collisions. Its assembly is not
in its repository nor in this one: without it the robot is drawn with simple shapes too (_plain), its run the same."""
import json
import math
import os
import re

from .. import config as RC
from ..made import alone
from ..hand import hand_xml
from ..model import MM, ROBOT_GROUP, _f, assemble_xml, inertia, tyre_pairs_xml
from . import cad
from . import config as Z

PCB_BOT = -Z.AXLE_OVER_PCB_MM - Z.PCB_THICK_MM
TIRE_SCALE = Z.WHEEL_RADIUS_MM / Z.TIRE_CAD_RADIUS_MM


_SAID = []


def _meshes():
    """Its meshes' manifest; [] without its STEP (and none made before): _plain()."""
    if not os.path.exists(Z.CAD_STEP) and not os.path.exists(os.path.join(Z.CAD_MESHES, 'manifest.json')):
        if not _SAID:
            print("ZoroBot3: drawn with simple shapes, its run the same (its 3D model is a file to fetch by hand: "
                  'docs/developers.md, Installing)')
            _SAID.append(True)
        return []
    with alone(Z.BUILD):
        return json.load(open(os.path.join(cad.ensure(Z.CAD_STEP, Z.CAD_MESHES), 'manifest.json')))


def _visual(entry, pos=(0, 0, 0)):
    return (f'<geom class="zvisual" mesh="z_{entry["file"][:-4]}" rgba="{_f(*entry["rgba"])}" '
            f'pos="{_f(*(v * MM for v in pos))}"/>')


def _shape(kind, pos, size, rgb, zaxis=None):
    """A visual shape: its centre and half sizes in mm."""
    axis = f' zaxis="{_f(*zaxis)}"' if zaxis else ''
    return (f'<geom class="zvisual" type="{kind}" pos="{_f(*(v * MM for v in pos))}" '
            f'size="{_f(*(v * MM for v in size))}" rgba="{_f(*rgb, 1)}"{axis}/>')


BOARD, BLACK, PURPLE, SILVER, YELLOW = (0.16, 0.14, 0.11), (0.1, 0.1, 0.1), (0.42, 0.0, 0.75), (0.7, 0.7, 0.72), (1.0, 0.8, 0.0)


def _plain():
    """Its chassis and its left and right wheels, in simple shapes, where its firmware's numbers and its photos have
    them: its board, battery, motors, fan and IR holders."""
    z, half, thick = -Z.AXLE_OVER_PCB_MM, Z.ROBOT_WIDTH / 2, Z.PCB_THICK_MM / 2
    nose, tail, inner = Z.BOARD_FRONT_MM - half, -Z.ROBOT_BACK_LENGTH, Z.WHEELS_SEPARATION / 2 - 5
    out = _shape('cylinder', (0, nose, z - thick), (half, thick), BOARD)
    out += _shape('box', (0, (nose + tail) / 2, z - thick), (inner, (nose - tail) / 2, thick), BOARD)
    out += _shape('box', (0, tail + 12, z - thick), (half, 12, thick), BOARD)
    out += _shape('box', (0, -3, 7), (18, 9, 6.5), YELLOW)
    out += _shape('cylinder', (0, 24, z + 4), (15, 3), PURPLE) + _shape('cylinder', (0, 24, 7), (4.25, 10), SILVER)
    for s in (-1, 1):
        out += _shape('cylinder', (s * 14, -17, z + 5), (4.25, 10), SILVER, (1, 0, 0))
    for _, (x, y), deg in Z.IR_SENSORS.values():
        a = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        for dz in (0, -7):                      # its emitter over its phototransistor
            out += _shape('cylinder', (x - 4 * a[0], y - 4 * a[1], Z.IR_Z_MM + dz), (3.2, 4.5), BLACK, (*a, 0))
    r = Z.WHEEL_RADIUS_MM
    wheels = [_shape('cylinder', (0, 0, 0), (r, 3.5), BLACK, (1, 0, 0)) +
              _shape('cylinder', (0, 0, 0), (r - 2.5, 3.7), PURPLE, (1, 0, 0)) +
              _shape('box', (0, 0, 0), (3.8, 1.2, r - 3), SILVER)] * 2      # a spoke: its turning seen
    return out, *wheels


def robot_xml(start_xy=(0.5, 0.5), prefix=''):
    r = Z.WHEEL_RADIUS_MM
    meshes = _meshes()
    chassis = ''.join(_visual(e) for e in meshes if e['body'] == 'chassis')
    plain = None if meshes else dict(zip(('chassis', 'l', 'r'), _plain()))
    if plain:
        chassis = plain['chassis']
    sites = ''.join(f'<site name="ir_{n}" pos="{_f(x * MM, y * MM, Z.IR_Z_MM * MM)}" size="0.0015" group="4" '
                    f'rgba="1 0 0 0.6"/>' for n, (_, (x, y), _d) in Z.IR_SENSORS.items())
    wheels = ''
    for side, s in (('l', -1), ('r', 1)):
        x = s * Z.WHEELS_SEPARATION / 2
        visual = plain[side] if plain else ''.join(_visual(e, (-x, 0, 0)) for e in meshes if e['body'] == f'wheel_{side}')
        wheels += f'''
      <body name="wheel_{side}" pos="{_f(x * MM, 0, 0)}">
        <joint name="wheel_{side}" type="hinge" axis="-1 0 0" armature="{Z.MOTOR_ROTOR_INERTIA * Z.GEAR ** 2:.3g}"/>
        <geom name="tire_{side}" class="ztire" type="ellipsoid" size="{_f(3.0 * MM, r * MM, r * MM)}" mass="0.004"/>
        {visual}
      </body>'''
    skids = ''.join(f'<geom name="skid_{n}" class="zskid" type="sphere" size="{1.5 * MM:.6g}" '
                    f'pos="{_f(0, y * MM, (-Z.AXLE_HEIGHT_MM + 0.3 + 1.5) * MM)}"/>' for n, y in (('front', 40), ('rear', -38)))
    # Collisions with the walls: the board's outline (a semicircle in front, 40.7 behind the axle) up to the fan's motor.
    cy, back, top = Z.BOARD_FRONT_MM - Z.ROBOT_WIDTH / 2, -Z.ROBOT_BACK_LENGTH, 18.0
    hull = (f'<geom name="hull" class="zhull" type="box" pos="{_f(0, (back + cy) / 2 * MM, (PCB_BOT + top) / 2 * MM)}" '
            f'size="{_f(Z.ROBOT_WIDTH / 2 * MM, (cy - back) / 2 * MM, (top - PCB_BOT) / 2 * MM)}"/>'
            f'<geom name="hull_front" class="zhull" type="cylinder" pos="{_f(0, cy * MM, (PCB_BOT + top) / 2 * MM)}" '
            f'size="{_f(Z.ROBOT_WIDTH / 2 * MM, (top - PCB_BOT) / 2 * MM)}"/>')
    i = Z.MASS_KG - 0.008
    wheels_yaw = 2 * 0.004 * (Z.WHEELS_SEPARATION / 2 / 1000) ** 2      # the two 4 g wheels at the track's ends
    xml = f'''
    <body name="robot" pos="{_f(start_xy[0] * RC.CELL_MM * MM, start_xy[1] * RC.CELL_MM * MM, Z.AXLE_HEIGHT_MM * MM)}">
      <freejoint name="robot"/>
      <inertial pos="{_f(*(v * MM for v in Z.COM_MM))}" mass="{i:.4f}" diaginertia="{_f(*inertia(6.4e-5 * i / 0.077, 4.1e-5 * i / 0.077, Z.YAW_INERTIA - wheels_yaw))}"/>
      {hull}{skids}
      {chassis}{sites}{wheels}
    </body>'''
    return re.sub(r'( name| joint)="', rf'\1="{prefix}', xml) if prefix else xml


def defaults_xml():
    return f'''
    <default class="zvisual"><geom type="mesh" group="{ROBOT_GROUP}" contype="0" conaffinity="0" mass="0"/></default>
    <default class="zhull"><geom group="3" contype="2" conaffinity="1" rgba="0 0 1 0.1" mass="0" friction="0.3"/></default>
    <default class="zskid"><geom group="3" contype="2" conaffinity="1" rgba="0 0 1 0.3" mass="0" friction="0.05 0.001 0.0001"/></default>
    <default class="ztire"><geom group="3" contype="2" conaffinity="1" rgba="0 0 0 0.3" friction="{Z.TIRE_FRICTION} 0.005 0.0001" condim="3" solref="0.004 1"/></default>'''


def assets_xml():
    return ''.join(
        f'<mesh name="z_{e["file"][:-4]}" file="{Z.CAD_MESHES}/{e["file"]}" inertia="shell" '
        f'scale="{_f(MM, *((MM * TIRE_SCALE,) * 2 if e["parts"] == ["Goma"] else (MM, MM)))}"/>' for e in _meshes())


def scene_xml(maze):
    """The maze with ZoroBot3 alone."""
    return assemble_xml('zorobot3_maze', maze, robot_xml() + hand_xml(), defaults_xml(), assets_xml(),
                        tyre_pairs_xml(Z.TIRE_FRICTION, Z.TYRE_CREEP))
