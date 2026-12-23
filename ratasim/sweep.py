"""One robot's run again and again with its numbers changed (--set) and its noise's seeds, in parallel: how its
result moves with each value, and how far it is from failing.

    ratasim sweep OUT_DIR ROBOT --vary MOTOR_R_OHM=2.6,2.8,3.0 [--vary TIRE_FRICTION=0.8,1.0] [--seeds 3]
                  [--maze oshwdem2026] [--max-s 120] [--workers 4] [-- its own options]

Every combination of the --vary values, each with seeds 0 .. --seeds - 1 (a robot with no --seed: once), as
`ratasim ROBOT --headless --set ... --json`. OUT_DIR gets each run's log and result, and sweep.csv: a row a run, its
values, seed, its times to the goal (each time it got there: its search, then its speed runs, with -- --run or as its
robot has them), touches, whether its firmware stopped. Printed at the end: each combination's runs at the goal, the
mean of their first times and of their best, and their touches.
"""
import argparse
import csv
import itertools
import os
import sys

from . import many, overrides, paths, registry
from .maze import maze_path


def run_one(out, robot, maze, max_s, values, seed, extra):
    tag = '__'.join([robot] + [f'{k}={v}' for k, v in values] + ([f's{seed}'] if seed is not None else []))
    tag = tag.replace('/', '_')
    args = ['--maze', maze, *extra]
    for k, v in values:
        args += ['--set', f'{k}={v}']
    if seed is not None:
        args += ['--seed', seed]
    wall_s = many.run(out, tag, robot, args, max_s)
    row = dict(values)
    row.update(seed='' if seed is None else seed, wall_s=wall_s, goal_s='', touches='', stopped='', error='')
    r = many.result(out, tag)
    if r:
        row.update(goal_s=' '.join(f"{g['time_s']:.3f}" for g in r['at_goal']), touches=len(r['touches']),
                   stopped=r['firmware_stopped'] or '')
    else:
        row['error'] = many.error(out, tag) or f'no result: see {tag}.log'
    return row, ('  '.join(f'{k}={v}' for k, v in values) + f"  seed {row['seed']!s:2} goal {row['goal_s'] or '-':8} "
                 f"touches {row['touches']} {row['stopped']} {row['error']}")


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    extra = []
    if '--' in args:
        i = args.index('--')
        args, extra = args[:i], args[i + 1:]
    p = argparse.ArgumentParser(prog='ratasim sweep', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    p.add_argument('robot')
    p.add_argument('--vary', action='append', default=[], metavar='NAME=V1,V2,...')
    p.add_argument('--seeds', type=int, default=1)
    p.add_argument('--maze', default='oshwdem2026')
    p.add_argument('--max-s', type=float, default=120)
    p.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    a = p.parse_args(args)
    if not registry.get(a.robot):
        raise SystemExit(f'ratasim sweep: no robot {a.robot!r}')
    message = paths.require(a.robot)
    if message:
        raise SystemExit(f'ratasim sweep: {message}')
    axes = []
    for v in a.vary:
        if '=' not in v:
            raise SystemExit(f'ratasim sweep: --vary {v}: not NAME=V1,V2,...')
        name, values = v.split('=', 1)
        overrides.find(registry.get(a.robot).module, name)      # a name that is none is told now, not by every run
        axes.append([(name, x) for x in values.split(',') if x])
    maze_path(a.maze)
    seeds = list(range(a.seeds)) if many.has_seed(a.robot) else [None]
    combos = list(itertools.product(*axes)) if axes else [()]
    os.makedirs(a.out, exist_ok=True)
    jobs = [(c, s) for c in combos for s in seeds]
    print(f'{len(jobs)} runs: {len(combos)} combination(s) x {len(seeds)} seed(s), {a.workers} at a time')
    rows = many.each(lambda j: run_one(a.out, a.robot, a.maze, a.max_s, j[0], j[1], extra), jobs, a.workers)
    names = [n for n, _ in (combos[0] if combos else ())]
    path = os.path.join(a.out, 'sweep.csv')
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=names + ['seed', 'goal_s', 'touches', 'stopped', 'wall_s', 'error'])
        w.writeheader()
        w.writerows(rows)
    print(f'\n{path}')
    for c in combos:
        mine = [r for r in rows if all(str(r[k]) == str(v) for k, v in c)]
        times = [[float(t) for t in r['goal_s'].split()] for r in mine if r['goal_s']]
        first, best = [t[0] for t in times], [min(t) for t in times]
        touches = [r['touches'] for r in mine if r['touches'] != '']
        print(('  '.join(f'{k}={v}' for k, v in c) or 'as it is') +
              f':  at the goal {len(times)}/{len(mine)}' + (f', {sum(first) / len(first):.2f} s' if times else '') +
              (f' (its best {sum(best) / len(best):.2f} s)' if best != first else '') +
              (f', touches {sum(touches) / len(touches):.1f}' if touches else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
