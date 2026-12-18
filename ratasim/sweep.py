"""One robot's run again and again with its numbers changed (--set) and its noise's seeds, in parallel: how its
result moves with each value, and how far it is from failing.

    ratasim sweep OUT_DIR ROBOT --vary MOTOR_R_OHM=2.6,2.8,3.0 [--vary TIRE_FRICTION=0.8,1.0] [--seeds 3]
                  [--maze oshwdem2026] [--max-s 120] [--workers 4] [-- its own options]

Every combination of the --vary values, each with seeds 0 .. --seeds - 1 (a robot with no --seed: once), as
`ratasim ROBOT --headless --set ... --json`. OUT_DIR gets each run's log and result, and sweep.csv: a row a run, its
values, seed, its first run's time to the goal, touches, whether its firmware stopped. Printed at the end: each
combination's runs at the goal, mean time and touches.
"""
import argparse
import csv
import itertools
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

from . import paths, registry


def has_seed(robot):
    out = subprocess.run([sys.executable, '-m', 'ratasim', robot, '--help'], capture_output=True, text=True,
                         cwd=paths.REPO, env=dict(os.environ, MUJOCO_GL='egl'))
    return '--seed' in out.stdout


def run_one(out, robot, maze, max_s, values, seed, extra):
    tag = '__'.join([robot] + [f'{k}={v}' for k, v in values] + ([f's{seed}'] if seed is not None else []))
    tag = tag.replace('/', '_')
    log, result = os.path.join(out, tag + '.log'), os.path.join(out, tag + '.json')
    cmd = [sys.executable, '-m', 'ratasim', robot, '--headless', '--maze', maze, '--max-s', str(max_s),
           '--json', result, *extra]
    for k, v in values:
        cmd += ['--set', f'{k}={v}']
    if seed is not None:
        cmd += ['--seed', str(seed)]
    if registry.get(robot).flash:
        cmd += ['--flash', os.path.join(out, tag + '.bin')]
    t0 = time.monotonic()
    with open(log, 'w') as f:
        f.write('$ ratasim ' + ' '.join(cmd[3:]) + '\n')
        f.flush()
        try:
            subprocess.run(cmd, cwd=paths.REPO, stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                           env=dict(os.environ, MUJOCO_GL='egl'), timeout=max_s * 5 + 300)
        except subprocess.TimeoutExpired:
            f.write('\n## TIMEOUT\n')
    row = dict(values)
    row.update(seed='' if seed is None else seed, wall_s=round(time.monotonic() - t0), goal_s='', touches='',
               stopped='', error='')
    try:
        r = json.load(open(result))
        row.update(goal_s=r['at_goal'][0]['time_s'] if r['at_goal'] else '', touches=len(r['touches']),
                   stopped=r['firmware_stopped'] or '')
    except (OSError, ValueError, KeyError):
        row['error'] = 'no result: see ' + os.path.basename(log)
    print('  '.join(f'{k}={v}' for k, v in values) + f"  seed {row['seed']!s:2} goal {row['goal_s'] or '-':8} "
          f"touches {row['touches']} {row['stopped']} {row['error']}", flush=True)
    return row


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
    axes = []
    for v in a.vary:
        if '=' not in v:
            raise SystemExit(f'ratasim sweep: --vary {v}: not NAME=V1,V2,...')
        name, values = v.split('=', 1)
        axes.append([(name, x) for x in values.split(',') if x])
    seeds = list(range(a.seeds)) if has_seed(a.robot) else [None]
    combos = list(itertools.product(*axes)) if axes else [()]
    os.makedirs(a.out, exist_ok=True)
    jobs = [(c, s) for c in combos for s in seeds]
    print(f'{len(jobs)} runs: {len(combos)} combination(s) x {len(seeds)} seed(s), {a.workers} at a time')
    with ThreadPoolExecutor(a.workers) as ex:
        rows = list(ex.map(lambda j: run_one(a.out, a.robot, a.maze, a.max_s, j[0], j[1], extra), jobs))
    names = [n for n, _ in (combos[0] if combos else ())]
    path = os.path.join(a.out, 'sweep.csv')
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=names + ['seed', 'goal_s', 'touches', 'stopped', 'wall_s', 'error'])
        w.writeheader()
        w.writerows(rows)
    print(f'\n{path}')
    for c in combos:
        mine = [r for r in rows if all(str(r[k]) == str(v) for k, v in c)]
        goals = [float(r['goal_s']) for r in mine if r['goal_s'] != '']
        touches = [r['touches'] for r in mine if r['touches'] != '']
        print(('  '.join(f'{k}={v}' for k, v in c) or 'as it is') +
              f':  at the goal {len(goals)}/{len(mine)}' + (f', {sum(goals) / len(goals):.2f} s' if goals else '') +
              (f', touches {sum(touches) / len(touches):.1f}' if touches else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
