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


def maze_xml(maze):
    cell, t, h, cap = C.CELL_MM * MM, C.WALL_MM * MM, C.WALL_H_MM * MM, C.CAP_MM * MM
    n = maze.size
    geoms = []

    sw, sd = C.SLOT_W_MM * MM, C.SLOT_D_MM * MM

    def block(name, cx, cy, sx, sy, kind='wall'):
        geoms.append(f'<geom name="{name}" class="{kind}" pos="{_f(cx, cy, (h - cap) / 2)}" '
                     f'size="{_f(sx / 2, sy / 2, (h - cap) / 2)}"/>')
        geoms.append(f'<geom class="{kind}_top" pos="{_f(cx, cy, h - cap / 2)}" '
                     f'size="{_f(sx / 2, sy / 2, cap / 2)}"/>')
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
    return floor + '\n'.join(geoms)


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
