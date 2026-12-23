"""Unmeasured values fitted to the real robot: a bench test (ratasim/bench.py) run again and again with them changed,
until one of its columns follows the same test's log from the real robot.

    ratasim fit ROBOT step REAL.csv --column speed_mm_s --params MOTOR_R_OHM,GEAR_EFFICIENCY [--duty 0.5] [--ms 1000]
                [--air] [--evals 60]

REAL.csv: the real robot's log of the same test, with a t_ms column (ms since the duty was set) and the column named
(as the bench names them: speed_mm_s, wheel_l_mm_s, turn_dps, current_l_a ...). The fit compares them where the log
has rows, up to the end of the bench's test, and minimises their RMS difference (Nelder-Mead, each value kept
positive). It prints the best values as --set options, and the RMS difference before and after.

A value is one of its config.py's, by its name there (as --set takes it: ratasim/overrides.py), and what its config.py
computes from it follows. A value that a fit moves far, or that two fits find differently, is not settled by that
test: fit it to another (step in the air and on the floor, spin), and check the result in mazes.
"""
import argparse
import ast
import csv
import importlib
import io
import math
import sys

import numpy as np

from . import bench, overrides, registry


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


def motor_made(motor):
    """Where a robot's MOTOR was made: (its robot module, the code after MOTOR =, the config names it reads)."""
    for m in list(sys.modules.values()):
        if getattr(m, 'MOTOR', None) is motor and getattr(m, '__file__', None):
            with open(m.__file__, encoding='utf-8') as f:
                for node in ast.parse(f.read()).body:
                    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'MOTOR'
                                                            for t in node.targets):
                        reads = {n.attr for n in ast.walk(node.value) if isinstance(n, ast.Attribute)}
                        return m, compile(ast.Expression(node.value), m.__file__, 'eval'), reads
    raise SystemExit('ratasim fit: where its MOTOR is made was not found (its robot.py\'s MOTOR = ...)')


class Fit:
    def __init__(self, slug, test, column, duty, ms, air, params):
        self.slug, self.test, self.column, self.duty, self.ms, self.air = slug, test, column, duty, ms, air
        self.robot, self.module, self.config = bench.make(slug)
        self.params = params
        self.where = [overrides.find(registry.get(slug).module, p) for p in params]
        self.start = [getattr(m, n) for m, n in self.where]
        for p, v in zip(params, self.start):
            if not isinstance(v, (int, float)) or v <= 0:
                raise SystemExit(f'ratasim fit: {p} is {v!r}: only positive numbers are fitted')

    def set(self, values):
        """These values in its config.py, its motor made again with them and, if they are more than its motor's,
        its robot too."""
        new = {}
        for (m, n), v in zip(self.where, values):
            new.setdefault(m, {})[n] = float(v)
        changed = {n for _, n in self.where}
        for m, those in new.items():
            changed |= set(overrides.follow(m, those))
        maker, code, reads = motor_made(self.module.MOTOR)
        vars(self.module.MOTOR).update(vars(eval(code, vars(maker))))       # noqa: S307: its own module's code
        if not changed <= reads:
            self.robot.fw.close()
            importlib.reload(self.module)
            self.robot, _, _ = bench.make(self.slug)

    def run(self, values):
        """The bench's test with these values: (t_ms, column)."""
        self.set(values)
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
        keep = (t_real >= 0) & (t_real <= t[-1])
        if not keep.any():
            raise SystemExit(f'ratasim fit: the log has no rows from 0 to {t[-1]:.0f} ms (its t_ms: since the duty was set)')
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
