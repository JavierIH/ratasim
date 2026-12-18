"""The quick checks: seconds, no simulation, no firmware built. Run before the robots' runs (tests/robots.py).

    python tests/quick.py

- every robot's classes against ratasim/contract.py;
- every robot listed in every list of the robots (the command line, its --help's modes, the HUD's roster, its
  submodules, the checks, the reference runs, CI): one missing from one of them is one added or renamed by halves;
- every maze (the bundled ones and the 525 classic ones) parses, and its text comes back as it was read;
- the stopwatch's runs and times, and a run's --json result;
- firmware builds: a source folder changed means a full build (fwlib.make's stamp).

Prints each check and exits 1 if one fails.
"""
import importlib
import json
import os
import re
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
os.environ.setdefault('MUJOCO_GL', 'egl')

FAILS = []


def check(name):
    def wrap(f):
        try:
            problems = f() or []
        except Exception as e:      # a check that breaks is a failed check
            problems = [f'{type(e).__name__}: {e}']
        print(f'{"OK  " if not problems else "FAIL"} {name}')
        for p in problems:
            print(f'     {p}')
        FAILS.extend(problems)
        return f
    return wrap


def robots():
    import robots as R
    return list(R.ROBOTS)


@check('the robots in every list')
def lists():
    from ratasim import cli, hud, modes, paths
    import reference
    names = set(robots())
    ci = open(os.path.join(os.path.dirname(HERE), '.github', 'workflows', 'ci.yml')).read()
    in_ci = set(re.search(r'robot: \[([^\]]*)\]', ci).group(1).replace(' ', '').split(','))
    lists = {'ratasim/cli.py COMMANDS': set(cli.COMMANDS), 'ratasim/hud.py ROSTER': set(hud.ROSTER),
             'ratasim/modes.py MODES': set(modes.MODES), 'ratasim/paths.py NEEDS': set(paths.NEEDS),
             'tests/reference.py ROBOTS': set(reference.ROBOTS),
             '.github/workflows/ci.yml': in_ci}
    lists['ratasim/paths.py NEEDS'] |= {'futura'}      # no submodule: its files from its maker's site
    out = []
    for where, have in lists.items():
        for n in sorted(names - have):
            out.append(f'{n} is not in {where}')
    return out


@check('every robot follows ratasim/contract.py')
def contract():
    from ratasim import contract as K
    out = []
    for name in robots():
        found = K.problems(*K.classes(importlib.import_module(f'ratasim.{name}.robot')))
        out += [f'{name}: {p}' for p in found]
    return out


@check('every maze parses, and its text comes back as read')
def mazes():
    from ratasim.maze import Maze, maze_names
    names = maze_names()
    out = []
    for name, path in names.items():
        m = Maze.load(path)
        again = Maze.parse(m.text())
        if again.walls != m.walls:
            out.append(f'{name}: its walls differ once written and read again')
    if len(names) < 6:
        out.append(f'only {len(names)} mazes (external/mazefiles not downloaded?)')
    return out


@check('a maze that is not one is refused; one with its goal walled off is warned of')
def bad_mazes():
    from ratasim.maze import Maze, maze_path
    out = []
    with tempfile.NamedTemporaryFile('w', suffix='.txt', delete=False) as f:
        f.write('hello\n')
    try:
        maze_path(f.name)
        out.append('a file that is not a maze was taken')
    except SystemExit:
        pass
    finally:
        os.unlink(f.name)
    m = Maze()
    for (x, y) in m.goal():
        for d in (1, 2, 4, 8):
            m.set(x, y, d)
    if not any('cannot be reached' in p for p in m.problems()):
        out.append('a goal walled in was not warned of')
    if Maze.generate(seed=1).problems():
        out.append(f'a generated maze has problems: {Maze.generate(seed=1).problems()}')
    return out


@check('the stopwatch: a run from the start cell to the goal')
def stopwatch():
    from ratasim.maze import Maze
    from ratasim.stopwatch import Stopwatch
    said = []
    w = Stopwatch(Maze(), say=said.append)
    w.update(0, (90, 90))
    w.update(1000, (90, 270))            # leaves the start cell
    w.update(5000, (7 * 180 + 90, 7 * 180 + 90))
    out = []
    if w.goals != [(1, 4000, 5000)]:
        out.append(f'its runs at the goal: {w.goals}, not [(1, 4000, 5000)]')
    if len(said) != 2:
        out.append(f'it said {said}')
    return out


@check("a run's --json result")
def json_result():
    from ratasim.maze import Maze
    from ratasim.runner import Runner
    from ratasim.stopwatch import Stopwatch
    run = Runner.__new__(Runner)
    pose = [90.0, 270.0, 0.0]
    run.r = types.SimpleNamespace(pose=lambda: pose, fw=types.SimpleNamespace(time_ms=lambda: 12345),
                                  maze=Maze())
    run.a = types.SimpleNamespace(maze='oshwdem2026', seed=3)
    run.title, run.t0, run.stopped = 'a robot', 0.0, None
    run.clock = Stopwatch(Maze(), say=lambda s: None)
    run.clock.goals = [(1, 4000, 5000)]
    run.clock.runs = 1
    run.touches = [(3000, 'post_1_1_0', [180, 180, 45])]
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'r.json')
        run.write_json(path)
        r = json.load(open(path))
    want = {'maze': 'oshwdem2026', 'seed': 3, 'simulated_s': 12.345, 'runs': 1,
            'at_goal': [{'run': 1, 'time_s': 4.0, 'at_s': 5.0}],
            'touches': [{'at_s': 3.0, 'geom': 'post_1_1_0', 'pose': [180, 180, 45]}]}
    return [f'{k}: {r.get(k)!r}, not {v!r}' for k, v in want.items() if r.get(k) != v]


@check('firmware builds: another source folder, a full build')
def builds():
    from ratasim.fwlib import make
    out = []
    with tempfile.TemporaryDirectory() as d:
        fw = os.path.join(d, 'fw')
        os.makedirs(fw)
        with open(os.path.join(fw, 'Makefile'), 'w') as f:
            f.write('$(OUT): src.c\n\t@echo built >> $(LOG); touch $@\n')
        open(os.path.join(fw, 'src.c'), 'w').close()
        log, lib = os.path.join(d, 'log'), os.path.join(d, 'build', 'lib.so')
        for src in ('a', 'a', 'b', 'b'):        # built, up to date, another folder: built again, up to date
            make(fw, lib, f'X_DIR={src}', f'OUT={lib}', f'LOG={log}')
        built = sum(1 for _ in open(log))
        if built != 2:
            out.append(f'built {built} times, not 2 (the first time, and when its folder changed)')
    return out


if __name__ == '__main__':
    print(f'{len(FAILS)} problem(s)' if FAILS else 'all quick checks pass')
    sys.exit(1 if FAILS else 0)
