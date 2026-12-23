"""A robot on the bench: its motors and sensors as they are simulated, with no maze and no firmware, to set beside
the same tests on the real robot. The output is CSV, one row a millisecond (step, spin) or a distance (ir).

    ratasim bench ROBOT step [--duty 0.5] [--ms 1000] [--air] [--out step.csv]   both motors at a duty, then off
    ratasim bench ROBOT spin [--duty 0.3] [--ms 1000] [--out spin.csv]           in place: left back, right ahead
    ratasim bench ROBOT ir [--out ir.csv]          facing a wall, 10 to 300 mm off it: each sensor's reading

step and spin: on an open floor (a maze's, its walls let through: it runs as far as it takes), each motor driven at
the duty for --ms, then at duty 0 for half as long (its driver shorting it: braking by its back-EMF), --air held up
off the floor. Each row: its wheels' speeds (rad/s and mm/s at the tyre), its speed ahead (mm/s), its turn rate
(deg/s), each motor's current (A) and where it is. ir: its foremost sensor (and its axle) this far from a wall's face ahead (mm), each sensor's distance
along its axis, and its reading as its robot class gives it to its firmware (ADC counts, light or mm, by robot, with
its noise; a pair, as its robot class gives it, in two columns), if it has one.

For a robot whose motors ratasim/motor.py models (its robot module's MOTOR): all but Gamusino (its speed by a table),
the MMkit (steppers), Miniskybot (servos) and Ratatron. What its own robot class adds around them (Fujin's rolling
drag, a fan's downforce, KOGUMA's battery sagging under load, UKMARSBOT's stiction) is not in it.
"""
import argparse
import importlib
import importlib.util
import inspect
import math
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

import mujoco   # noqa: E402

from . import contract, paths, registry   # noqa: E402
from .ir import Hits   # noqa: E402
from .maze import Maze   # noqa: E402
from .model import MM, WALL_GROUP   # noqa: E402


def known(slug):
    """This robot, its submodules here."""
    r = registry.get(slug)
    message = paths.require(slug) if r else f'no robot {slug!r}'
    if message:
        raise SystemExit(f'ratasim: {message}')
    return r


def make(slug):
    """Its robot in an empty maze, and its robot module."""
    r = known(slug)
    if importlib.util.find_spec(r.module + '.robot') is None:
        raise SystemExit(f'ratasim bench: {slug} has no robot.py: only its model is simulated')
    module = importlib.import_module(r.module + '.robot')
    if not hasattr(module, 'MOTOR'):
        raise SystemExit(f'ratasim bench: {slug}: its motors are not ratasim/motor.py\'s (bench: ' +
                         'not gamusino, mmkit, miniskybot, ratatron)')
    robot_class, _ = contract.classes(module)
    return robot_class(Maze(16)), module, importlib.import_module(r.module + '.config')


def radius_m(robot, config):
    if hasattr(robot, 'r'):
        return robot.r
    for name in ('WHEEL_RADIUS_MM', 'WHEEL_RADIUS'):
        if hasattr(config, name):
            r = getattr(config, name)
            return (sum(r.values()) / len(r) if isinstance(r, dict) else r) * MM     # one a side: their mean
    raise SystemExit('ratasim bench: its wheel radius is not known (WHEEL_RADIUS_MM)')


def put_down(robot, cell):
    """In that cell facing north; a robot that is not put down (ZoroBot3) stays in its start cell, facing north."""
    try:
        robot.put_down(cell, 0.0)
    except ValueError:
        pass


def drive(robot, module, config, duties, ms, air, out):
    """Each motor at its duty for ms, then at 0 for ms / 2: a row each millisecond. Returns how many of the ms driven
    its tyres slipped (a wheel's speed over a tenth and 20 mm/s off the floor's under it). The walls are let through: at half
    its battery ZoroBot3 is at the far one, 2.6 m off, in 0.8 s, and the rest of its test would be its crash."""
    motor = module.MOTOR
    volts = getattr(config, 'MOTOR_DRIVER_V', None) or robot.battery_v
    r = radius_m(robot, config)
    m, d = robot.model, robot.data
    walls = m.geom_group == WALL_GROUP
    m.geom_contype[walls] = m.geom_conaffinity[walls] = 0
    mujoco.mj_resetData(m, d)        # as its model starts: still, every run alike
    mujoco.mj_forward(m, d)
    put_down(robot, (8, 1))
    a = robot.free_qpos
    held = None
    if air:
        held = d.qpos[a:a + 7].copy()
        held[2] += getattr(robot, 'LIFT_M', 0.08)
    out.write('t_ms,duty_l,duty_r,wheel_l_rad_s,wheel_r_rad_s,wheel_l_mm_s,wheel_r_mm_s,speed_mm_s,turn_dps,'
              'current_l_a,current_r_a,x_mm,y_mm,heading_deg\n')
    wheels = [d.xpos[m.jnt_bodyid[m.joint(f'wheel_{side}').id]] for side in 'lr']
    slipped, half = 0, math.dist(*wheels) / 2
    for t in range(int(ms * 1.5) + 1):
        duty = duties if t < ms else (0.0, 0.0)
        for _ in range(2):
            for s, u in zip('lr', duty):
                d.ctrl[robot.act[s]] = motor.torque(u, volts, d.qvel[robot.wheel_dof[s]])
            if held is not None:
                d.qpos[a:a + 7] = held
                d.qvel[robot.free_dof:robot.free_dof + 6] = 0
            mujoco.mj_step(m, d)
        w = [d.qvel[robot.wheel_dof[s]] for s in 'lr']
        x, y, h = robot.pose()
        vx, vy = d.qvel[robot.free_dof], d.qvel[robot.free_dof + 1]
        ahead = (-vx * math.sin(math.radians(h)) + vy * math.cos(math.radians(h))) / MM
        current = [(max(-1.0, min(1.0, u)) * volts - motor.ke * wi * motor.gear) / motor.r_ohm for u, wi in zip(duty, w)]
        turn = math.degrees(d.qvel[robot.free_dof + 5])
        off = max(abs(wi * r - ahead * MM - side * half * math.radians(turn)) for wi, side in zip(w, (-1, 1))) / MM
        slipped += t < ms and not air and off > max(20, 0.1 * max(abs(wi * r / MM) for wi in w))
        row = [t, *duty, *w, *(wi * r / MM for wi in w), ahead, turn, *current, x, y, h]
        out.write(','.join(f'{v:.6g}' for v in row) + '\n')
    return slipped


def told(slipped, ms):
    """What a test on the floor says if its tyres slipped (drive's), or ''."""
    return '' if slipped < 0.1 * ms else (
        f'its tyres slipped {slipped} of the {ms} ms: past their grip its speed says how they hold, not how its motors '
        'pull (a lower --duty, or --air)')


READINGS = ('ir_counts', 'ir_signals', 'ir_light', 'ir', 'ir_mm', 'beam_mm')     # the first its robot class has


def reading(robot):
    """Every sensor's reading as its robot class gives it to its firmware (READINGS: ADC counts, light or mm, by
    robot): {name: value}, or {} if it has none of those."""
    for name in READINGS:
        f = getattr(robot, name, None)
        if f is None or not callable(f):
            continue
        try:
            if 'name' in inspect.signature(f).parameters:
                return {n: f(n) for n in robot.IR_SENSORS}
            got = f()
        except TypeError:
            continue
        if isinstance(got, dict):
            return dict(got)
        if isinstance(got, (list, tuple)) and len(got) == len(robot.IR_SENSORS):
            return dict(zip(robot.IR_SENSORS, got))
        return {}
    return {}


def ir(robot, out):
    """Facing the north wall, its foremost sensor from 10 mm to 300 mm off its face, in 5 mm steps."""
    m, d = robot.model, robot.data
    face = 16 * 180 - 6        # the outer wall's face (mm): 12 mm walls
    put_down(robot, (8, 15))
    a = robot.free_qpos
    d.qpos[a] = 8.5 * 180 * MM      # in the middle of the row of cells
    mujoco.mj_forward(m, d)
    names = list(robot.IR_SENSORS)
    ahead = max(robot.sensor_ray(n)[0][1] for n in names) / MM - d.qpos[a + 1] / MM   # its sensors ahead of its axle
    hits = Hits(m, d, robot.body, math.nan)
    rows, pairs = [], set()
    for gap in range(10, 305, 5):
        d.qpos[a + 1] = (face - gap - ahead) * MM
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        axis = [hits(*robot.sensor_ray(n))[0] for n in names]
        got = reading(robot)
        pairs |= {n for n, v in got.items() if isinstance(v, (tuple, list))}
        rows.append((gap, gap + ahead, axis, got))
    # a reading that is a pair (Futura's: its emitter on, off; Bulebule's: off, what its emitter adds): two columns
    cols = [c for n in names for c in ((f'reading_{n}_0', f'reading_{n}_1') if n in pairs else (f'reading_{n}',))]
    out.write('sensor_to_wall_mm,axle_to_wall_mm,' + ','.join(f'axis_{n}_mm' for n in names) + ',' +
              ','.join(cols) + '\n')
    for gap, axle, axis, got in rows:
        values = []
        for n in names:
            v = got.get(n, float('nan'))
            values += list(v) if n in pairs else [v]
        out.write(','.join(f'{x:.6g}' for x in [gap, axle, *axis, *values]) + '\n')


def main(argv=None):
    p = argparse.ArgumentParser(prog='ratasim bench', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('robot')
    p.epilog = '--set NAME=VALUE (repeatable): one of its numbers changed (ratasim/overrides.py).'
    p.add_argument('test', choices=('step', 'spin', 'ir'))
    p.add_argument('--duty', type=float, help='each motor\'s duty, 0..1 (step 0.5, spin 0.3)')
    p.add_argument('--ms', type=int, default=1000, help='how long it is driven (ms)')
    p.add_argument('--air', action='store_true', help='held up: its wheels in the air')
    p.add_argument('--out', help='its CSV here (default: the terminal)')
    from . import overrides
    args, sets = overrides.split(sys.argv[1:] if argv is None else list(argv))
    a = p.parse_args(args)
    overrides.apply(known(a.robot).module, sets)
    robot, module, config = make(a.robot)
    out = open(a.out, 'w') if a.out else sys.stdout
    try:
        if a.test == 'ir':
            ir(robot, out)
        else:
            u = a.duty if a.duty is not None else (0.5 if a.test == 'step' else 0.3)
            slipped = drive(robot, module, config, (u, u) if a.test == 'step' else (-u, u), a.ms, a.air, out)
            if told(slipped, a.ms):
                print(f'ratasim bench: {told(slipped, a.ms)}', file=sys.stderr)
    finally:
        if a.out:
            out.close()
            print(f'{a.out}: ratasim bench {a.robot} {a.test}')
        robot.fw.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
