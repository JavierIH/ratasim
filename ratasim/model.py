"""The maze in MuJoCo, every robot's (black floor, white walls, red tops; each robot's scene adds itself to it)."""
from . import config as C

MM = 0.001
WALL_GROUP = 1          # geom group of the walls and posts: the only thing the IR rays see
ROBOT_GROUP = 2

def _f(*v):
    return ' '.join(f'{x:.6g}' for x in v)


def inertia(xx, yy, zz):
    """A body's diaginertia with this turning inertia zz: MuJoCo refuses one over xx + yy (no solid has it), as a
    measured or a --set one can be; then xx and yy are scaled up to a flat plate's, whose zz is their sum."""
    k = max(1.0, zz * (1 + 1e-5) / (xx + yy))
    return xx * k, yy * k, zz


def _tops_mesh_xml(name, tops, z0, z1):
    """Many tops as one mesh: blocks (x, y, width along x, along y; m) from z0 to z1, their undersides left out."""
    v, f = [], []
    for cx, cy, sx, sy in tops:
        k = len(v)
        for z in (z0, z1):
            v += [(cx + a * sx / 2, cy + b * sy / 2, z) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        f += [(k + 4, k + 5, k + 6), (k + 4, k + 6, k + 7)]
        for a, b in ((0, 1), (1, 2), (2, 3), (3, 0)):
            f += [(k + a, k + b, k + b + 4), (k + a, k + b + 4, k + a + 4)]
    return (f'<mesh name="{name}" inertia="shell" smoothnormal="false" vertex="{" ".join(_f(*p) for p in v)}" '
            f'face="{" ".join(f"{a} {b} {c}" for a, b, c in f)}"/>')


def classes_xml(p, tyre_friction, skid='friction="0.05 0.001 0.0001"', hull_on_floor=True, tyre=''):
    """The classes of a robot's geoms, their names with its prefix p: visual (a mesh, or the shape it says: drawn, no
    weight, nothing touches it), hull (its collisions with the walls, and the floor), skid (what it slides on: these
    attributes) and tire (its friction; tyre: other attributes)."""
    touches = 'group="3" contype="2" conaffinity="1"'
    return f'''
    <default class="{p}visual"><geom type="mesh" group="{ROBOT_GROUP}" contype="0" conaffinity="0" mass="0"/></default>
    <default class="{p}hull"><geom group="3" contype="2" conaffinity="{int(hull_on_floor)}" rgba="0 0 1 0.1" mass="0" friction="0.3"/></default>
    <default class="{p}skid"><geom {touches} rgba="0 0 1 0.3" mass="0" {skid}/></default>
    <default class="{p}tire"><geom {touches} rgba="0 0 0 0.3" condim="3" solref="0.004 1" friction="{tyre_friction} 0.005 0.0001" {tyre}/></default>'''


def maze_xml(maze):
    """The maze: its floor, its walls and posts as boxes (the red tops only drawn, all of them two meshes: thousands of
    geoms fewer for every step and every ray), and those meshes, for the scene's <asset>."""
    cell, t, h, cap = C.CELL_MM * MM, C.WALL_MM * MM, C.WALL_H_MM * MM, C.CAP_MM * MM
    sw, sd = C.SLOT_W_MM * MM, C.SLOT_D_MM * MM
    n = maze.size
    geoms, tops = [], {'post': [], 'wall': []}

    def block(name, cx, cy, sx, sy, kind='wall'):
        geoms.append(f'<geom name="{name}" class="{kind}" pos="{_f(cx, cy, (h - cap) / 2)}" '
                     f'size="{_f(sx / 2, sy / 2, (h - cap) / 2)}"/>')
        tops[kind].append((cx, cy, sx, sy))
    # Posts: a slot in every face, so a post is a core inside the slots' bottoms and four corner blocks beside them.
    core, corner = t - 2 * sd, (t - sw) / 2
    q = (t + sw) / 4                # the corner blocks' centres from the post's centre
    for px in range(n + 1):
        for py in range(n + 1):
            cx, cy = px * cell, py * cell
            block(f'post_{px}_{py}', cx, cy, core, core, 'post')
            for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
                block(f'post_{px}_{py}_{i}', cx + sx * q, cy + sy * q, corner, corner, 'post')
    # Walls: from face to face of the posts, a tongue (slot wide, slot deep) at each end in the slot.
    for x, y, kind in maze.segments():
        if kind == 'h':
            cx, cy, along = (x + 0.5) * cell, y * cell, (1, 0)
        else:
            cx, cy, along = x * cell, (y + 0.5) * cell, (0, 1)
        long_, end = cell - t, (cell - t + sd) / 2
        block(f'wall_{kind}_{x}_{y}', cx, cy, *((long_, t) if kind == 'h' else (t, long_)))
        tongue = (sd, sw) if kind == 'h' else (sw, sd)
        for s in (1, -1):
            block(f'wall_{kind}_{x}_{y}_{"ab"[s < 0]}', cx + s * along[0] * end, cy + s * along[1] * end, *tongue)
    side = n * cell
    floor = (f'<geom name="floor" type="plane" pos="{_f(side / 2, side / 2, 0)}" size="{_f(side / 2 + 0.3, side / 2 + 0.3, 0.05)}" '
             f'material="floor" condim="3" friction="0.05 0.001 0.0001"/>')
    drawn = {kind: blocks for kind, blocks in tops.items() if blocks}       # (a maze may have no walls)
    geoms += [f'<geom class="{kind}_top" mesh="{kind}_tops"/>' for kind in drawn]
    return floor + '\n'.join(geoms), ''.join(_tops_mesh_xml(f'{kind}_tops', blocks, h - cap, h)
                                             for kind, blocks in drawn.items())


def motors_xml(prefix=''):
    """A robot's two motors, on its wheels' joints."""
    return ''.join(f'<motor name="{prefix}motor_{s}" joint="{prefix}wheel_{s}"/>' for s in 'lr')


def assemble_xml(name, maze, robots, defaults='', assets='', rest='', *, prefixes=('',), fill_light=True):
    """A MuJoCo scene: the lights and the maze (None: neither), robots (their <body>s, and a hand's: ratasim/hand.py),
    their own defaults and assets, rest (their contacts and equalities), and each one's two motors, by its names'
    prefix."""
    world = ''
    if maze:
        centre = maze.size * C.CELL_MM * MM / 2
        walls, tops = maze_xml(maze)
        assets += tops
        world = f'<light pos="{_f(centre, centre, 3)}" dir="0 0 -1" diffuse="0.7 0.7 0.7" castshadow="true"/>'
        if fill_light:
            world += (f'<light pos="{_f(centre - 1, centre - 2, 2)}" dir="0.3 0.6 -0.7" diffuse="0.35 0.35 0.35" '
                      'castshadow="false"/>')
        world += walls
    return f'''<mujoco model="{name}">
  <compiler angle="degree" inertiafromgeom="auto"/>
  <option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="10" noslip_iterations="4"/>
  <visual>
    <global offwidth="1920" offheight="1080" azimuth="90" elevation="-55"/>
    <quality shadowsize="4096"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/>
  </visual>
  <default>
    <default class="wall"><geom type="box" group="{WALL_GROUP}" rgba="0.95 0.95 0.95 1" contype="1" conaffinity="2"/></default>
    <default class="wall_top"><geom type="mesh" group="0" rgba="0.85 0.05 0.05 1" contype="0" conaffinity="0"/></default>
    <default class="post"><geom type="box" group="{WALL_GROUP}" rgba="0.72 0.72 0.75 1" contype="1" conaffinity="2"/></default>
    <default class="post_top"><geom type="mesh" group="0" rgba="0.45 0.02 0.02 1" contype="0" conaffinity="0"/></default>
    {defaults}
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.25 0.27 0.3" rgb2="0.05 0.05 0.06" width="256" height="256"/>
    <material name="floor" rgba="0.02 0.02 0.02 1" specular="0.1" shininess="0.1"/>
    {assets}
  </asset>
  <worldbody>
    {world}
    {robots}
  </worldbody>
  {rest}
  <actuator>{"".join(motors_xml(p) for p in prefixes)}</actuator>
</mujoco>'''


def wire_xml(points, r_mm, rgba, cls, n=14):
    """A cable through these control points (mm, its body's frame): a Bezier curve in n capsules of radius r_mm,
    geoms of class cls (visual)."""
    def at(t):
        pts = [tuple(p) for p in points]
        while len(pts) > 1:
            pts = [tuple(a[i] + (b[i] - a[i]) * t for i in range(3)) for a, b in zip(pts, pts[1:])]
        return pts[0]
    curve = [at(k / n) for k in range(n + 1)]
    return ''.join(f'<geom class="{cls}" type="capsule" fromto="{_f(*(v * MM for v in a + b))}" size="{r_mm * MM:.6g}" '
                   f'rgba="{rgba}"/>' for a, b in zip(curve, curve[1:]))


def torus_mesh_xml(name, big_mm, small_mm, nu=36, nv=10):
    """A torus around x (an O-ring, a tyre's round edge): its mesh asset, its vertices and faces (mm to m)."""
    import math
    v, f = [], []
    for i in range(nu):
        a = 2 * math.pi * i / nu
        for j in range(nv):
            b = 2 * math.pi * j / nv
            rr = big_mm + small_mm * math.cos(b)
            v.append((small_mm * math.sin(b), rr * math.cos(a), rr * math.sin(a)))
    for i in range(nu):
        for j in range(nv):
            a, b = i * nv + j, ((i + 1) % nu) * nv + j
            c, d = ((i + 1) % nu) * nv + (j + 1) % nv, i * nv + (j + 1) % nv
            f += [(a, b, c), (a, c, d)]
    return (f'<mesh name="{name}" vertex="{" ".join(_f(*(c * MM for c in p)) for p in v)}" '
            f'face="{" ".join(" ".join(map(str, t)) for t in f)}"/>')


def tyre_pairs_xml(friction, creep, prefix=''):
    """A robot's two tyres (its geoms {prefix}tire_l and _r) on the floor as explicit contacts, their friction as stiff
    as creep says (MuJoCo's solreffriction: its time constant and damping ratio; None or (): MuJoCo's own, no pairs).
    With MuJoCo's default soft friction a tyre creeps under a small force: sideways in turns, along under drag
    (ratasim bench ROBOT step shows it as its wheels turning faster than it goes)."""
    if not creep:
        return ''
    mu = friction
    return '<contact>' + ''.join(
        f'<pair geom1="{prefix}tire_{s}" geom2="floor" condim="3" friction="{mu} {mu} 0.005 0.0001 0.0001" '
        f'solref="0.004 1" solreffriction="{_f(*creep)}"/>' for s in 'lr') + '</contact>'
