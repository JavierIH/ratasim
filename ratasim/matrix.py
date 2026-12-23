#!/usr/bin/env python3
"""Robots x mazes x their runs, in parallel: which reach the goal, in what time, and where they touch a wall first.
For comparing the simulator's changes on more than one maze (a change that helps in one maze only is a fit to it).

    ratasim matrix OUT_DIR [--robots zorobot,koguma,fujin|all] [--mazes oshwdem2026,spiral,...] [--runs SUBSTR]
                           [--seeds 0,1] [--workers N]
    ratasim matrix OUT_DIR --table [--md]   # the table of a matrix run (or still running), from its logs
    ratasim matrix OUT_DIR --best [--md]    # shorter: each robot's first time at the goal and its quickest
    ratasim matrix OUT_DIR --args='--start wall'    # these options added to every run (a change to try everywhere)
    ratasim matrix OUT_DIR --robots zorobot --fw makers,~/src/ZoroBot3     # its firmware from these folders, each in
                                            # every run ("makers": its submodule's): your change beside theirs

Each run is one robot's command (its ROBOT's matrix, ratasim/registry.py, as its makers start it; ratasim ROBOT
--help; its plain run if it declares none) with --headless, --maze and --max-s, its log and its result in
OUT_DIR/ROBOT__MAZE__RUN[__sSEED].log and .json; OUT_DIR/summary.csv, one row a run. A run that goes on from another
(Ratatron's races, from its search's map in its flash) waits for it and starts with a copy of its flash.
The mazes default to MAZES: the OSHWDEM 2026 one, the test mazes of ratasim/mazes (a spiral: straights and 90 deg
turns between walls; stairs: a diagonal) and two classic competition ones (external/mazefiles: Portugal 2025's final,
All Japan 2025's expert final). (practice_E and practice_F are Ratatron's practice field: their goal, 3,2, is not the
centre.)
"""
import argparse
import csv
import os
import re
import shlex
from typing import NamedTuple

from . import firmware, many, paths, registry
from .maze import maze_path

MAZES = ['oshwdem2026', 'spiral', 'stairs', 'Portugal-2025-Final', 'alljapan-046-2025-exp-fin']
CELL_MM = 180
BACK_WALL = 'wall_h_0_0'    # the start cell's, where robots rest and square themselves up: not a touch here


class Job(NamedTuple):
    robot: str
    maze: str
    run: str                # its name, @ and its firmware's folder's after it if --fw names some
    args: tuple
    max_s: float
    seed: int | None        # None: it takes none
    after: str              # the run whose flash it goes on from, or ''

    def tag(self, run=None):
        """The name of its files, or of another run's in the same maze with the same seed."""
        seed = '' if self.seed is None else f'__s{self.seed}'
        return f'{self.robot}__{self.maze}__{run or self.run}{seed}'.replace('/', '_')      # /: a maze's file


def cell(x, y):
    return f'({int(x // CELL_MM)},{int(y // CELL_MM)})'


def parse(text):
    """What the log of a run with no result yet (still running, or stopped) tells: (runs started, its times at the
    goal, its touches (s, geom, x, y))."""
    goals = re.findall(r'stopwatch: run \d+ at the goal \(\d+, \d+\) in ([\d.]+) s', text)
    touches = re.findall(r'\[\s*([\d.]+)\] touches (\S+) at \[(-?\d+), (-?\d+), ', text)
    touches += [(t, geom, x, y) for t, x, y, geom in re.findall(      # Ratatron's runner
        r'\[\s*([\d.]+)\] the robot touches a wall at x=(-?\d+) y=(-?\d+) mm, .*\((\S+)\)', text)]
    return (len(re.findall(r'stopwatch: run \d+ started', text)), list(map(float, goals)),
            [(float(t), geom, int(x), int(y)) for t, geom, x, y in touches])


def row_of(out, tag):
    """What a run did, from its result, or from its log if it has none (yet)."""
    r = many.result(out, tag)
    if r:
        starts, goals = r['runs'], [g['time_s'] for g in r['at_goal']]
        touches = [(t['at_s'], t['geom'], *t['pose'][:2]) for t in r['touches']]
    else:
        with open(os.path.join(out, tag + '.log'), errors='replace') as f:
            starts, goals, touches = parse(f.read())
    touches = [t for t in touches if t[1] != BACK_WALL]
    first = '{:.2f} s {} {}'.format(touches[0][0], cell(*touches[0][2:]), touches[0][1]) if touches else ''
    return {'starts': starts, 'at_goal': len(goals), 'goal_s': ' '.join(f'{t:.3f}' for t in goals),
            'touches': len(touches), 'first_touch': first, 'end_s': r['simulated_s'] if r else '',
            'end_cell': cell(*r['end_pose'][:2]) if r else '', 'halted': r and r['firmware_stopped'] or '',
            'error': '' if r else many.error(out, tag)}


def runs_of(robot):
    """Its ROBOT's matrix, or its plain run for one that declares none: [(name, options, seconds, seeded, the run
    whose flash it goes on from or '')]."""
    return [(*run, '')[:5] for run in robot.matrix or [('run', [], 300, many.has_seed(robot.slug))]]


def place(row):
    """Where a row goes in the table: its robot's place in the registry, its run's in the robot's matrix."""
    robot, (run, _, label) = registry.get(row['robot']), row['run'].partition('@')
    names = [r[0] for r in robot.matrix] if robot else []
    return (robot.order if robot else 1e9), row['robot'], (names.index(run) if run in names else 1e9), run, label


def wanted(runs, names):
    """The runs that --runs names (a list, or a part of a name; '': all), and the ones they go on from."""
    listed = names.split(',')
    out = {r[0] for r in runs if not names or r[0] in listed or len(listed) == 1 and names in r[0]}
    return [r for r in runs if r[0] in out | {r[4] for r in runs if r[0] in out}]


def firmwares(robot, text):
    """--fw's folders: {what its runs are called with it ('search@LABEL'): its options}; {'': []} for none."""
    out = {}
    for f in filter(None, text.split(',')):
        path = f if f == 'makers' else firmware.find(robot, f)
        label = base = '@' + os.path.basename(path)
        n = 2
        while label in out:                 # two folders of one name
            label, n = f'{base}-{n}', n + 1
        out[label] = [] if f == 'makers' else ['--fw', path]
    return out or {'': []}


def run_one(out, job, extra=()):
    seed = '' if job.seed is None else job.seed
    args = ['--maze', job.maze, *job.args, *extra, *([] if job.seed is None else ['--seed', seed])]
    wall_s = many.run(out, job.tag(), job.robot, args, job.max_s, job.tag(job.after) if job.after else None)
    row = {'robot': job.robot, 'maze': job.maze, 'run': job.run, 'seed': seed, 'wall_s': wall_s,
           **row_of(out, job.tag())}
    return row, (f"{job.robot:9} {job.maze:26} {job.run:24} {seed!s:2} goal {row['goal_s'] or '-':18} "
                 f"touch {row['first_touch'] or '-':28} end {row['end_cell']} {row['halted']} {row['error']}")


def table(rows, markdown=False):
    """Robot and run down, mazes across: its times at the goal (its search's, then its speed run's), and x with the
    cell it first touched a wall in (or where it ended, if it reached no goal and touched nothing)."""
    mazes = list(dict.fromkeys(r['maze'] for r in rows))
    cells = {}
    for r in rows:
        text = ' '.join(f'{float(t):.1f}' for t in r['goal_s'].split())
        if r['first_touch']:
            text += ' x' + r['first_touch'].split()[2]
        elif not text:
            text = 'x' + r['end_cell'] + ('?' if not r['end_s'] else '')
        cells.setdefault((r['robot'], r['run']), {}).setdefault(r['maze'], []).append(text.strip())
    lines = [['', '', *mazes]] + [[*k, *(' / '.join(of.get(m, [])) for m in mazes)] for k, of in cells.items()]
    if markdown:
        return in_markdown(lines)
    w = max(len(f'{robot} {run}') for robot, run, *_ in lines) + 2
    return '\n'.join(f'{robot} {run}'.ljust(w) + ''.join(c[:19].ljust(20) for c in of) for robot, run, *of in lines)


def in_markdown(lines):
    return '\n'.join('| ' + ' | '.join(line) + ' |' for line in [lines[0], ['---'] * len(lines[0]), *lines[1:]])


def best(out, rows, markdown=False):
    """Two tables, mazes down and robots across: the first time each robot was at the goal, in the quickest of its
    searches there, and its quickest time there of all, by its search or after it. *: it touched a wall on that way;
    -: no run of its reached it. Not its runs that are given the maze (--known)."""
    mazes = sorted({r['maze'] for r in rows}, key=lambda m: (MAZES.index(m) if m in MAZES else len(MAZES), m))
    found = {}
    for r in rows:
        robot, name = registry.get(r['robot']), r['run'].partition('@')[0]
        given = any('--known' in run[1] for run in (robot.matrix if robot else []) if run[0] == name)
        after = any(run[4:] for run in (robot.matrix if robot else []) if run[0] == name)
        label = r['robot'] + r['run'][len(name):]
        of = found.setdefault(label, {}).setdefault(r['maze'], ([], []))
        did = not given and many.result(out, r['tag']) or {'at_goal': []}
        for n, g in enumerate(did['at_goal']):
            touched = any(g['at_s'] - g['time_s'] <= t['at_s'] <= g['at_s'] and t['geom'] != BACK_WALL
                          for t in did['touches'])
            of[1].append((g['time_s'], touched))
            if n == 0 and not after:
                of[0].append((g['time_s'], touched))
    texts = []
    for i, title in enumerate(('Its first time at the goal, s', 'Its quickest time at the goal, s')):
        lines = [[title, *found]]
        for maze in mazes:
            times = [min(of.get(maze, ([], []))[i], default=None) for of in found.values()]
            lines.append([maze, *('-' if t is None else f'{t[0]:.1f}' + '*' * t[1] for t in times)])
        w = [max(len(line[k]) for line in lines) + 2 for k in range(len(lines[0]))]
        texts.append(in_markdown(lines) if markdown else
                     '\n'.join(''.join(c.ljust(n) for c, n in zip(line, w)).rstrip() for line in lines))
    return '\n\n'.join(texts)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    p.add_argument('--robots', default='zorobot,koguma,fujin', help="their commands, comma separated, or 'all': "
                   'every one that looks for the goal (its ROBOT has a matrix) and whose submodules are here')
    p.add_argument('--mazes', default=','.join(MAZES))
    p.add_argument('--runs', default='', help='only these runs: names, comma separated, or a part of one')
    p.add_argument('--seeds', default='', help='seeds, comma separated (robots that take --seed)')
    p.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    p.add_argument('--fw', default='', metavar='DIR,...', help="its firmware from each of these folders ('makers': its "
                   "submodule's; the starter's examples by their names), side by side")
    p.add_argument('--args', default='', help="options added to every run's command (e.g. '--start wall')")
    p.add_argument('--table', action='store_true', help="only print the table of OUT's runs")
    p.add_argument('--best', action='store_true', help="only print each robot's first time at the goal and its "
                   "quickest, in each maze of OUT's runs")
    p.add_argument('--md', action='store_true', help='the table in Markdown, its cells whole')
    a = p.parse_args()
    if a.table or a.best:         # from its logs (a matrix still running, or one stopped, has no summary yet)
        rows = []
        for n in sorted(os.listdir(a.out) if os.path.isdir(a.out) else []):
            if n.endswith('.log'):
                robot, maze, name, *seed = n[:-4].split('__')
                rows.append({'robot': robot, 'maze': maze, 'run': name, 'seed': seed[0][1:] if seed else '',
                             'tag': n[:-4],
                             **row_of(a.out, n[:-4])})
        if not rows:
            raise SystemExit(f'ratasim matrix: no runs in {a.out}')
        rows.sort(key=place)
        print(best(a.out, rows, a.md) if a.best else table(rows, a.md))
        return
    robots = []
    for slug in a.robots.split(','):
        if slug != 'all' and not registry.get(slug):
            raise SystemExit(f'ratasim matrix: no robot {slug!r} (ratasim help: the robots)')
        robots += [registry.get(slug)] if slug != 'all' else [
            r for r in registry.robots().values() if r.matrix and not any(map(paths.empty, r.needs))]
    seeds = [int(s) for s in a.seeds.split(',')] if a.seeds else [None]
    mazes = a.mazes.split(',')
    for maze in mazes:
        maze_path(maze)                 # a name that is none is told now, not by every run
    for r in robots:                    # and a submodule that is not here
        for f in a.fw.split(','):
            message = paths.require(r.slug, ask=False, fw=firmware.find(r, f) if f not in ('', 'makers') else None)
            if message:
                raise SystemExit(f'ratasim matrix: {message}')
    jobs = list(dict.fromkeys(
        Job(r.slug, maze, name + label, (*args, *fw), max_s, seed, after and after + label)
        for r in robots for name, args, max_s, seeded, after in wanted(runs_of(r), a.runs)
        for maze in mazes for label, fw in firmwares(r, a.fw).items()
        for seed in (seeds if seeded else [None])))
    if not jobs:
        raise SystemExit(f'ratasim matrix: no runs {a.runs!r}: ' + '; '.join(
            f'{r.slug} has {", ".join(m[0] for m in runs_of(r))}' for r in robots))
    jobs.sort(key=lambda j: (j.after != '', -j.max_s))     # the long ones first; after them, those that go on from one
    of = {j.tag(): j for j in jobs}
    os.makedirs(a.out, exist_ok=True)
    print(f'{len(jobs)} runs, {a.workers} at a time')
    rows = many.each(lambda j: run_one(a.out, j, shlex.split(a.args)), jobs, a.workers,
                     lambda j: of[j.tag(j.after)] if j.after else None)
    rows.sort(key=lambda r: (*place(r), mazes.index(r['maze']), r['seed']))
    with open(os.path.join(a.out, 'summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print('\n' + table(rows, a.md))


if __name__ == '__main__':
    main()
