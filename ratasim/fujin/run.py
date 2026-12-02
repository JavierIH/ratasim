"""Fujin in the simulator: switches it on in the start cell, picks its search with its buttons and starts it with a
hand in front of its front sensors, as its makers do; then its search runs: to the goal and back to the start, its map
in its EEPROM. With --run, then a speed run on that map, started from its menu as its makers do. Optionally records
a video.

    ratasim fujin [--maze oshwdem2026] [--mode slow|medium|fast] [--run|--known] [--run-speed S] [--run-mode M] [--backup]
                  [--headless] [--record out.mp4] [--max-s N] [--echo]

--mode: its search's speeds (slow: 0.3 m/s, no fan; medium and fast, faster, its fan on).
--run: after its search, put back in the start cell, a speed run to the goal on the map it saved; --run-speed its
speeds (custom, slow, medium, fast, super), --run-mode its moves (smooth, diagonals, time: the path its time-based
floodfill picks, hardcoded: its makers' fixed sequence), --backup the map it saved at the goal.
--known: no search, the maze written in its EEPROM (every wall known), then its run.
"""
import os
import re
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from .. import maze as MZ   # noqa: E402
from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from ..start import play   # noqa: E402
from . import config as F   # noqa: E402
from .robot import FRobot   # noqa: E402


def report_map(r):
    """Its saved map against the maze: the walls its search believes that are not there, and those it missed, among
    the cells it visited (their walls known)."""
    saved, real = r.saved_maze(), r.maze
    names = {MZ.N: 'N', MZ.E: 'E', MZ.S: 'S', MZ.W: 'W'}
    phantom, missed = [], []
    for x in range(real.size):
        for y in range(real.size):
            for d in (MZ.N, MZ.E):
                a, b = saved.has(x, y, d), real.has(x, y, d)
                if a and not b:
                    phantom.append(f'({x},{y}){names[d]}')
                elif b and not a:
                    missed.append(f'({x},{y}){names[d]}')
    print(f'its map: {len(phantom)} walls not there {" ".join(phantom[:12])}; {len(missed)} walls not seen')


class FRun(Runner):
    def __init__(self, r, a):
        super().__init__(r, a, 'Fujin (Team Raiju)', led=r.led, max_s=300)
        self.now_state, self.searched, self.over, self.ran, self.run_over = None, False, False, False, False
        self.dump = []

    def output(self, out):
        if self.run_over and self.a.dump_log:
            self.dump.append(out)
        super().output(out)

    def heard(self, line):
        m = re.match(r'state:(\w+)', line)
        if not m:
            return
        r, t = self.r, self.stamp()
        if m[1] == 'Search':
            self.searched = True
            print(f'{t} its search started')
        elif m[1] == 'Idle' and self.searched and not self.over:
            self.over = True
            print(f'{t} its search over at {[round(v) for v in r.pose()]}')
        elif m[1] == 'Run':
            self.ran = True
            print(f'{t} its run started')
        elif m[1] == 'Idle' and self.ran and not self.run_over:
            self.run_over = True
            print(f'{t} its run over at {[round(v) for v in r.pose()]} in {list(self.clock.cell(r.pose()))}')
        self.now_state = m[1]


def main(argv=None):
    p = parser('ratasim fujin', __doc__)
    p.add_argument('--mode', default='slow', choices=('slow', 'medium', 'fast'))
    p.add_argument('--run', action='store_true', help='after its search, a speed run on the map it saved')
    p.add_argument('--run-speed', default='slow', choices=F.RUN_SPEEDS)
    p.add_argument('--run-mode', default='smooth', choices=F.RUN_MODES)
    p.add_argument('--backup', action='store_true', help='its run on the map it saved at the goal')
    p.add_argument('--dump-log', metavar='TXT',
                   help="after its run, its Logger's record of it (button 1 held in idle: its print_log, as its "
                        "makers' logs in external/fujin/scripts/logs) written here")
    p.add_argument('--known', action='store_true',
                   help='no search: the maze written in its EEPROM (every wall known), then its run (--run)')
    add_common_args(p, max_s=300)
    a = p.parse_args(argv)
    run = FRun(FRobot(Maze.load(maze_path(a.maze)), seed=a.seed), a)
    r = run.r
    if a.known:
        a.run = run.over = True
        play(r, [('say', 'switched on'), ('wait', 3000)], run.run, run.say)
        r.load_maze()
        run.say('its maze written in its EEPROM')
    else:
        run.start(F.start((0, 0), 0.0, a.mode))
        print(f'{run.stamp()} started: {run.searched or run.now_state == "Search"}')
        if run.rec:
            run.rec.status = f'searching ({a.mode}): to the goal and back'
        run.until(lambda: run.over)
        run.run(1000, fast=True)
        if run.over:
            report_map(r)
    if a.run and run.over:
        run.start(F.run_start((0, 0), 0.0, a.run_speed, a.run_mode, a.backup))
        print(f'{run.stamp()} run started: {run.ran}')
        if run.rec:
            run.rec.status = f'its run ({a.run_speed}, {a.run_mode}): to the goal'
        end = r.fw.time_ms() + 60000
        while r.fw.time_ms() < end and run.ran and not run.run_over:
            if not run.run(500):
                break
        run.run(1000, fast=True)
        if a.dump_log and run.run_over:
            dump = run.dump
            dump.clear()
            r.press(1, 900)
            quiet = 0
            while quiet < 3 and run.run(1000, fast=True):     # until it has printed it all
                quiet = 0 if dump and dump[-1] is not None else quiet + 1
                dump.append(None)
            with open(a.dump_log, 'w') as f:
                f.write(''.join(t for t in dump if t).replace('\r', ''))
            print(f'its log written to {a.dump_log}')
    if run.console:
        run.until()
    run.end()


if __name__ == '__main__':
    sys.exit(main())
