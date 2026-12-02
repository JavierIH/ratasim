"""Ratatron's MuJoCo scene: the maze (ratasim/model.py) and the robot built from its CAD."""
import json
import os
import struct

from ..model import MM, ROBOT_GROUP, WALL_GROUP, _f, maze_xml   # noqa: F401 (WALL_GROUP: its robot's users')
from . import config as C

# Visual meshes exported from mechanics/freecad/ratatron.fcstd (sim/export_cad.py), in the assembly frame:
# one per colour and body (robot, wheel_l, wheel_r).
with open(os.path.join(C.ASSETS, 'parts.json')) as _fp:
    PARTS = json.load(_fp)
LED_X_MM = [-18.5, -13.5, -8.5, 8.5, 13.5, 18.5]    # LEDs 1-3 left, 4-6 right (the CAD's)
LED_RGBA = (1.0, 0.0, 0.0, 1.0)     # the CAD's six LEDs: one part of this colour, split in six (led_meshes)


def led_meshes():
    """The CAD's LED part split by LED (each triangle to the nearest LED_X_MM): six inline <mesh>, mm -> m."""
    part = next(p for p in PARTS if p['body'] == 'robot' and tuple(p['rgba']) == LED_RGBA)
    d = open(os.path.join(C.ASSETS, part['mesh'] + '.stl'), 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    tris = [struct.unpack('<9f', d[84 + 50 * i + 12:84 + 50 * i + 48]) for i in range(n)]
    groups = [[] for _ in LED_X_MM]
    for t in tris:
        x = (t[0] + t[3] + t[6]) / 3
        groups[min(range(len(LED_X_MM)), key=lambda i: abs(LED_X_MM[i] - x))].append(t)
    out = []
    for i, g in enumerate(groups):
        verts = ' '.join(f'{v * MM:.6g}' for t in g for v in t)
        faces = ' '.join(str(k) for k in range(3 * len(g)))
        out.append(f'<mesh name="led_{i + 1}" vertex="{verts}" face="{faces}"/>')
    return ''.join(out)


def robot_xml():
    z0 = -C.GROUND_Z_MM * MM        # the CAD frame's height above the floor
    r = C.TIRE_RADIUS_MM * MM     # contact: a 2 mm band of the tire at CONTACT_X_MM (the 13 mm cylinder touched on its edges)
    meshes = ''.join(f'<geom class="visual" mesh="{p["mesh"]}" rgba="{_f(*p["rgba"])}"/>'
                     for p in PARTS if p['body'] == 'robot' and tuple(p['rgba']) != LED_RGBA)
    leds = ''.join(f'<geom name="led{i + 1}" class="visual" mesh="led_{i + 1}" material="led_off"/>'
                   for i in range(len(LED_X_MM)))      # robot.py switches led_off / led_on as the firmware's LEDs
    sites = ''.join(f'<site name="ir_{name}" pos="{_f(*(v * MM for v in pos))}" size="0.0015" group="4" rgba="1 0 0 0.6"/>'
                    for name, (_, _, pos, _) in C.IR_SENSORS.items())
    wheels = ''
    for side, sign in (('l', -1), ('r', 1)):
        cx = sign * C.CONTACT_X_MM * MM
        vis = ''.join(f'<geom class="visual" mesh="{p["mesh"]}" pos="{_f(-cx, 0, -C.AXLE_Z_MM * MM)}" rgba="{_f(*p["rgba"])}"/>'
                      for p in PARTS if p['body'] == f'wheel_{side}')
        wheels += f'''
      <body name="wheel_{side}" pos="{_f(cx, 0, C.AXLE_Z_MM * MM)}">
        <joint name="wheel_{side}" type="hinge" axis="-1 0 0" armature="2e-6"/>
        <geom name="tire_{side}" class="tire" type="cylinder" size="{_f(r, 0.001)}" euler="0 90 0" mass="0.004"/>
        {vis}
      </body>'''
    # The CAD's caps as their whole spheres: the same contact with the floor, the rest inside the hull.
    skids = ''.join(f'<geom name="skid_{name}" class="skid" type="sphere" '
                    f'pos="{_f(0, y * MM, (C.SKID_Z_MM + C.SKID_R_MM) * MM)}" size="{C.SKID_R_MM * MM:.6g}"/>'
                    for name, y in zip(('front', 'rear'), C.SKID_Y_MM))
    com = _f(*(v * MM for v in C.COM_MM))
    return f'''
    <body name="robot" pos="{_f(0.5 * C.CELL_MM * MM, 0.5 * C.CELL_MM * MM, z0)}">
      <freejoint name="robot"/>
      <inertial pos="{com}" mass="{C.MASS_KG - 0.008:.4f}" diaginertia="5e-5 4e-5 7e-5"/>
      <geom name="hull" class="hull" type="box" pos="{_f(0, 8 * MM, 15 * MM)}" size="{_f(36 * MM, 37 * MM, 20 * MM)}"/>
      {skids}
      {meshes}{leds}{sites}{wheels}
    </body>'''


def scene_xml(maze):
    mesh_assets = ''.join(f'<mesh name="{p["mesh"]}" file="{p["mesh"]}.stl" scale="0.001 0.001 0.001" inertia="shell"/>'
                          for p in PARTS if tuple(p['rgba']) != LED_RGBA) + led_meshes()
    centre = maze.size * C.CELL_MM * MM / 2
    return f'''<mujoco model="ratatron_maze">
  <compiler meshdir="{C.ASSETS}" angle="degree" inertiafromgeom="auto"/>
  <option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="10" noslip_iterations="4"/>
  <visual>
    <global offwidth="1280" offheight="960" azimuth="90" elevation="-55"/>
    <quality shadowsize="4096"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/>
  </visual>
  <default>
    <default class="wall"><geom type="box" group="{WALL_GROUP}" rgba="0.95 0.95 0.95 1" contype="1" conaffinity="2"/></default>
    <default class="wall_top"><geom type="box" group="0" rgba="0.85 0.05 0.05 1" contype="0" conaffinity="0"/></default>
    <default class="post"><geom type="box" group="{WALL_GROUP}" rgba="0.72 0.72 0.75 1" contype="1" conaffinity="2"/></default>
    <default class="post_top"><geom type="box" group="0" rgba="0.45 0.02 0.02 1" contype="0" conaffinity="0"/></default>
    <default class="visual"><geom type="mesh" group="{ROBOT_GROUP}" contype="0" conaffinity="0" mass="0"/></default>
    <default class="hull"><geom group="3" contype="2" conaffinity="1" rgba="0 0 1 0.1" mass="0" friction="0.3"/></default>
    <default class="skid"><geom group="3" contype="2" conaffinity="1" rgba="0 0 1 0.3" mass="0" friction="0.05 0.001 0.0001"/></default>
    <default class="tire"><geom group="3" contype="2" conaffinity="1" rgba="0 0 0 0.3" friction="0.6 0.005 0.0001" condim="3" solref="0.004 1"/></default>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.25 0.27 0.3" rgb2="0.05 0.05 0.06" width="256" height="256"/>
    <material name="floor" rgba="0.02 0.02 0.02 1" specular="0.1" shininess="0.1"/>
    <material name="led_off" rgba="0.3 0.04 0.04 1" specular="0.6" shininess="0.8"/>
    <material name="led_on" rgba="1 0.12 0.06 1" emission="1" specular="0.6" shininess="0.8"/>
    {mesh_assets}
  </asset>
  <worldbody>
    <light pos="{_f(centre, centre, 3)}" dir="0 0 -1" diffuse="0.7 0.7 0.7" castshadow="true"/>
    <camera name="top" pos="{_f(centre, centre, 4.2)}" xyaxes="1 0 0 0 1 0"/>
    {maze_xml(maze)}
    {robot_xml()}
  </worldbody>
  <actuator>
    <motor name="motor_l" joint="wheel_l"/>
    <motor name="motor_r" joint="wheel_r"/>
  </actuator>
</mujoco>'''
