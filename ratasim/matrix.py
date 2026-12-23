#!/usr/bin/env python3
"""Robots x mazes x their runs, in parallel: which reach the goal, in what time, and where they touch a wall first.
For comparing the simulator's changes on more than one maze (a change that helps in one maze only is a fit to it).

    ratasim matrix OUT_DIR [--robots zorobot,koguma,fujin] [--mazes oshwdem2026,spiral,...] [--runs SUBSTR]
                           [--seeds 0,1] [--workers N]
    ratasim matrix OUT_DIR --table          # the table of a matrix run (or still running), from its logs
    ratasim matrix OUT_DIR --args='--start wall'    # these options added to every run (a change to try everywhere)
    ratasim matrix OUT_DIR --robots zorobot --fw makers,~/src/ZoroBot3     # its firmware from these folders, each in
                                            # every run ("makers": its submodule's): your change beside theirs

Each run is one robot's command (its ROBOT's matrix, ratasim/registry.py, as its makers start it; ratasim ROBOT
--help; its plain run if it declares none) with --headless, --maze and --max-s, its log and its result in OUT_DIR/ROBOT__MAZE__RUN[__sSEED].log and
.json; OUT_DIR/summary.csv, one row a run. The mazes default to MAZES: the OSHWDEM 2026 one, the test mazes of ratasim/mazes (a spiral: straights
and 90 deg turns between walls; stairs: a diagonal) and two classic competition ones (external/mazefiles: Portugal
2025's final, All Japan 2025's expert final). (practice_E and practice_F are Ratatron's practice field: their goal,
3,2, is not the centre.)
"""
import argparse
import csv
import os
import re
import shlex
import sys

from . import firmware, many, registry
from .maze import maze_path

MAZES = ['oshwdem2026', 'spiral', 'stairs', 'Portugal-2025-Final', 'alljapan-046-2025-exp-fin']
CELL_MM = 180


def cell(x, y):
    return f'({int(x // CELL_MM)},{int(y // CELL_MM)})'


def parse(text):
    """What the log of a run with no result yet (still running, or stopped) tells: its stopwatch's runs (started, at
    the goal and when) and its wall touches."""
    goals = re.findall(r'stopwatch: run (\d+) at the goal \((\d+), (\d+)\) in ([\d.]+) s', text)
    touches = re.findall(r'\[\s*([\d.]+)\] touches (\S+) at \[(-?\d+), (-?\d+), (-?\d+)\]', text)
    touches += [(t, geom, x, y, h) for t, x, y, h, geom in re.findall(      # Ratatron's runner
        r'\[\s*([\d.]+)\] the robot touches a wall at x=(-?\d+) y=(-?\d+) mm, heading (-?[\d.]+) deg \((\S+)\)', text)]
    first = f'{touches[0][0]} s {cell(int(touches[0][2]), int(touches[0][3]))} {touches[0][1]}' if touches else ''
    return {'starts': len(re.findall(r'stopwatch: run \d+ started', text)), 'at_goal': len(goals),
            'goal_s': ' '.join(t for *_, t in goals), 'touches': len(touches), 'first_touch': first,
            'end_s': '', 'end_cell': '', 'halted': '', 'error': ''}


def told(r):
    """The same of a run's result (its --json), with where it ended and what it said if its firmware stopped."""
    t = r['touches'][0] if r['touches'] else None
    return {'starts': r['runs'], 'at_goal': len(r['at_goal']),
            'goal_s': ' '.join(f"{g['time_s']:.3f}" for g in r['at_goal']), 'touches': len(r['touches']),
            'first_touch': f"{t['at_s']:.2f} s {cell(*t['pose'][:2])} {t['geom']}" if t else '',
            'end_s': r['simulated_s'], 'end_cell': cell(*r['end_pose'][:2]), 'halted': r['firmware_stopped'] or '',
            'error': ''}


def row_of(out, tag):
    """A run's row: from its result, or from its log if it has none."""
    r = many.result(out, tag)
    if r:
        return told(r)
    with open(os.path.join(out, tag + '.log'), errors='replace') as f:
        row = parse(f.read())
    row['error'] = many.error(out, tag)
    return row


def runs_of(robot):
    """Its ROBOT's matrix, or its plain run for one that declares none."""
    return registry.get(robot).matrix or [('run', [], 300, many.has_seed(robot))]


def firmwares(text):
    """--fw's folders: {what its runs are called with it ('search@LABEL'): its options}; {'': []} for none."""
    out = {}
    for f in filter(None, text.split(',')):
        path = os.path.abspath(os.path.expanduser(f))
        if f != 'makers' and not os.path.isdir(path):
            raise SystemExit(f'ratasim matrix: --fw {f}: no such folder')
        label = base = '@' + ('makers' if f == 'makers' else os.path.basename(path))
        n = 2
        while label in out:                 # two folders of one name
            label, n = f'{base}-{n}', n + 1
        out[label] = [] if f == 'makers' else ['--fw', path]
    return out or {'': []}


def run_one(out, job, extra=()):
    robot, maze, name, args, max_s, seed = job
    tag = f'{robot}__{maze}__{name}' + ('' if seed is None else f'__s{seed}')
    tag = tag.replace('/', '_')         # a maze's file
    args = ['--maze', maze, *args, *extra] + ([] if seed is None else ['--seed', seed])
    wall_s = many.run(out, tag, robot, args, max_s)
    row = {'robot': robot, 'maze': maze, 'run': name, 'seed': '' if seed is None else seed, 'wall_s': wall_s}
    row.update(row_of(out, tag))
    return row, (f"{robot:9} {maze:26} {name:24} {row['seed']!s:2} goal {row['goal_s'] or '-':18} "
                 f"touch {row['first_touch'] or '-':28} end {row['end_cell']} {row['halted']} {row['error']}")


def table(rows):
    """Robot and run down, mazes across: its times at the goal (its search's, then its speed run's), and x with the
    cell it first touched a wall in (or where it ended, if it reached no goal and touched nothing)."""
    mazes = list(dict.fromkeys(r['maze'] for r in rows))
    keys = list(dict.fromkeys((r['robot'], r['run']) for r in rows))
    cells = {}
    for r in rows:
        text = ' '.join(f'{float(t):.1f}' for t in r['goal_s'].split())
        if r['first_touch']:
            text += ' x' + r['first_touch'].split()[2]
        elif not text:
            text = 'x' + r['end_cell'] + ('?' if not r['end_s'] else '')
        cells.setdefault((r['robot'], r['run'], r['maze']), []).append(text.strip())
    w = max(len(f'{k[0]} {k[1]}') for k in keys) + 2
    cw = 20
    lines = [''.ljust(w) + ''.join(m[:cw - 2].ljust(cw) for m in mazes)]
    for k in keys:
        lines.append(f'{k[0]} {k[1]}'.ljust(w) + ''.join(' | '.join(cells.get(k + (m,), ['']))[:cw - 1].ljust(cw)
                                                         for m in mazes))
    return '\n'.join(lines)


def wanted(name, runs):
    names = runs.split(',')
    return not runs or name in names or (len(names) == 1 and runs in name)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    p.add_argument('--robots', default='zorobot,koguma,fujin')
    p.add_argument('--mazes', default=','.join(MAZES))
    p.add_argument('--runs', default='', help='only these runs: names, comma separated, or a part of one')
    p.add_argument('--seeds', default='', help='seeds, comma separated (robots that take --seed)')
    p.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    p.add_argument('--fw', default='', metavar='DIR,...', help="its firmware from each of these folders ('makers': its "
                   'submodule\'s), side by side')
    p.add_argument('--args', default='', help="options added to every run's command (e.g. '--start wall')")
    p.add_argument('--table', action='store_true', help='only print the table of OUT/summary.csv')
    a = p.parse_args()
    summary = os.path.join(a.out, 'summary.csv')
    if a.table:         # from its logs (a matrix still running, or one stopped, has no summary yet)
        rows = []
        for n in sorted(os.listdir(a.out)):
            if n.endswith('.log'):
                robot, maze, name, *seed = n[:-4].split('__')
                rows.append({'robot': robot, 'maze': maze, 'run': name, 'seed': seed[0][1:] if seed else '',
                             **row_of(a.out, n[:-4])})
        if not rows:
            raise SystemExit(f'ratasim matrix: no runs in {a.out}')
        print(table(rows))
        return
    os.makedirs(a.out, exist_ok=True)
    seeds = [int(s) for s in a.seeds.split(',')] if a.seeds else [None]
    robots = a.robots.split(',')
    for robot in robots:
        if not registry.get(robot):
            sys.exit(f'ratasim matrix: no robot {robot!r} (ratasim help: the robots)')
        if a.fw and not firmware.variable(registry.get(robot)):
            sys.exit(f'ratasim matrix: {robot} takes no --fw')
    runs = {robot: runs_of(robot) for robot in robots}
    jobs = [(robot, maze, name + label, [*args, *fw], max_s, seed if seeded else None)
            for robot in robots for maze in a.mazes.split(',')
            for name, args, max_s, seeded in runs[robot] if wanted(name, a.runs)
            for label, fw in firmwares(a.fw).items()
            for seed in (seeds if seeded else [None])]
    jobs = list(dict.fromkeys((j[0], j[1], j[2], tuple(j[3]), j[4], j[5]) for j in jobs))
    jobs.sort(key=lambda j: -j[4])      # the long ones first
    if not jobs:
        raise SystemExit(f'ratasim matrix: no runs {a.runs!r}: ' + '; '.join(
            f'{robot} has {", ".join(m[0] for m in runs[robot])}' for robot in robots))
    for maze in dict.fromkeys(j[1] for j in jobs):
        maze_path(maze)                 # a name that is none is told now, not by every run
    print(f'{len(jobs)} runs, {a.workers} at a time')
    rows = many.each(lambda j: run_one(a.out, j, shlex.split(a.args)), jobs, a.workers)
    rows.sort(key=lambda r: (r['robot'], r['run'], r['maze'], str(r['seed'])))
    with open(summary, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print('\n' + table(rows))


if __name__ == '__main__':
    main()
