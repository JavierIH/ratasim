"""Unmeasured values fitted to the real robot: a bench test (ratasim/bench.py) run again and again with them changed,
until one of its columns follows the same test's log from the real robot.

    ratasim fit ROBOT step REAL.csv --column speed_mm_s --params MOTOR_R_OHM,GEAR_EFFICIENCY [--duty 0.5] [--ms 1000]
                [--air] [--evals 60]

REAL.csv: the real robot's log of the same test, with a t_ms column (ms since the duty was set) and the column named
(as the bench names them: speed_mm_s, wheel_l_mm_s, turn_dps, current_l_a ...). The fit compares them where the log
has rows, up to the end of the bench's test, and minimises their RMS difference (Nelder-Mead, each value kept
positive). It prints the best values as --set options, and the RMS difference before and after.

The motor's values (MOTOR_KE or MOTOR_KT, MOTOR_R_OHM, GEAR, GEAR_EFFICIENCY, MOTOR_FRICTION_NM) are changed in its
motor (ratasim/motor.py); any other config.py value, the robot made again with it. A value that a fit moves far, or
that two fits find differently, is not settled by that test: fit it to another (step in the air and on the floor,
spin), and check the result in mazes.
"""
import argparse
import csv
import io
import math
import sys

import numpy as np

from . import bench, registry

MOTOR_ATTR = {'MOTOR_KE': 'ke', 'MOTOR_KT': 'ke', 'MOTOR_R_OHM': 'r_ohm', 'GEAR': 'gear',
              'GEAR_EFFICIENCY': 'efficiency', 'MOTOR_FRICTION_NM': 'friction_nm'}


def read_log(path, column):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if not rows or 't_ms' not in rows[0] or column not in rows[0]:
        raise SystemExit(f'ratasim fit: {path} needs the columns t_ms and {column}')
    t = np.array([float(r['t_ms']) for r in rows])
    v = np.array([float(r[column]) for r in rows])
    return t, v


def nelder_mead(f, x0, evals, step=0.15):
    """f's minimum near x0 (a few dimensions), in at most evals calls."""
    n = len(x0)
    simplex = [np.array(x0, float)] + [np.array(x0, float) + step * np.eye(n)[i] for i in range(n)]
    values = [f(x) for x in simplex]
    used = n + 1
    while used < evals:
        order = np.argsort(values)
        simplex, values = [simplex[i] for i in order], [values[i] for i in order]
        centre = np.mean(simplex[:-1], axis=0)
        worst = simplex[-1]
        r = centre + (centre - worst)
        fr = f(r)
        used += 1
        if fr < values[0]:
            e = centre + 2 * (centre - worst)
            fe = f(e)
            used += 1
            simplex[-1], values[-1] = (e, fe) if fe < fr else (r, fr)
        elif fr < values[-2]:
            simplex[-1], values[-1] = r, fr
        else:
            c = centre + 0.5 * (worst - centre)
            fc = f(c)
            used += 1
            if fc < values[-1]:
                simplex[-1], values[-1] = c, fc
            else:
                for i in range(1, n + 1):
                    simplex[i] = simplex[0] + 0.5 * (simplex[i] - simplex[0])
                    values[i] = f(simplex[i])
                    used += 1
        if max(values) - min(values) < 1e-9 * (1 + abs(min(values))):
            break
    i = int(np.argmin(values))
    return simplex[i], values[i]


class Fit:
    def __init__(self, slug, test, column, duty, ms, air, params):
        self.slug, self.test, self.column, self.duty, self.ms, self.air = slug, test, column, duty, ms, air
        self.robot, self.module, self.config = bench.make(slug)
        self.params = params
        self.start = []
        for p in params:
            if p in MOTOR_ATTR:
                self.start.append(getattr(self.module.MOTOR, MOTOR_ATTR[p]))
            elif hasattr(self.config, p):
                self.start.append(float(getattr(self.config, p)))
            else:
                raise SystemExit(f'ratasim fit: {self.config.__name__} has no {p}')
            if self.start[-1] <= 0:
                raise SystemExit(f'ratasim fit: {p} is {self.start[-1]}: only positive values are fitted')
        self.remake = any(p not in MOTOR_ATTR for p in params)

    def run(self, values):
        """The bench's test with these values: (t_ms, column)."""
        for p, v in zip(self.params, values):
            if p in MOTOR_ATTR:
                setattr(self.module.MOTOR, MOTOR_ATTR[p], v)
            else:
                setattr(self.config, p, v)
        if self.remake:
            self.robot.fw.close()
            self.robot, _, _ = bench.make(self.slug)
        out = io.StringIO()
        u = self.duty
        bench.drive(self.robot, self.module, self.config, (u, u) if self.test == 'step' else (-u, u), self.ms,
                    self.air, out)
        rows = list(csv.DictReader(io.StringIO(out.getvalue())))
        if self.column not in rows[0]:
            raise SystemExit(f'ratasim fit: the bench has no column {self.column} ({", ".join(rows[0])})')
        return np.array([float(r['t_ms']) for r in rows]), np.array([float(r[self.column]) for r in rows])

    def rms(self, values, t_real, v_real):
        t, v = self.run(values)
        keep = t_real <= t[-1]
        return math.sqrt(float(np.mean((np.interp(t_real[keep], t, v) - v_real[keep]) ** 2)))


def main(argv=None):
    p = argparse.ArgumentParser(prog='ratasim fit', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('robot')
    p.epilog = '--set NAME=VALUE (repeatable): one of its numbers changed (ratasim/overrides.py).'
    p.add_argument('test', choices=('step', 'spin'))
    p.add_argument('log', help="the real robot's CSV of the same test")
    p.add_argument('--column', default='speed_mm_s')
    p.add_argument('--params', required=True, help='the values fitted, separated by commas')
    p.add_argument('--duty', type=float)
    p.add_argument('--ms', type=int, default=1000)
    p.add_argument('--air', action='store_true')
    p.add_argument('--evals', type=int, default=60, help='bench runs, at most')
    from . import overrides
    args, sets = overrides.split(sys.argv[1:] if argv is None else list(argv))
    a = p.parse_args(args)
    if registry.get(a.robot):
        overrides.apply(registry.get(a.robot).module, sets)
    t_real, v_real = read_log(a.log, a.column)
    duty = a.duty if a.duty is not None else (0.5 if a.test == 'step' else 0.3)
    fit = Fit(a.robot, a.test, a.column, duty, a.ms, a.air, a.params.split(','))
    x0 = np.log(fit.start)
    seen = []

    def cost(x):
        e = fit.rms(np.exp(x), t_real, v_real)
        seen.append(e)
        print(f'  {len(seen):3d}  ' + '  '.join(f'{n}={v:.5g}' for n, v in zip(fit.params, np.exp(x))) +
              f'  rms {e:.4g}', flush=True)
        return e

    before = cost(x0)
    best, after = nelder_mead(cost, x0, a.evals)
    print(f'{a.column}: rms {before:.4g} with its values, {after:.4g} with')
    print('  ' + ' '.join(f'--set {n}={v:.5g}' for n, v in zip(fit.params, np.exp(best))))
    fit.robot.fw.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
