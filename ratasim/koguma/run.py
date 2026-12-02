"""KOGUMA-CHAN Mk3 in the simulator: switched on in the start cell, its mode 0 number picked by turning its right
wheel and its search started with a hand in front of its sensors, as its maker does; then its search runs, to the
goal (the maze's middle) and back, and what its number adds after it (8 to 11: its fastest run). Optionally records
a video.

    ratasim koguma [--maze oshwdem2026] [--number 1] [--headless] [--record out.mp4] [--max-s N] [--echo]

--number: its mode 0 number (its README): 1 its slalom search at 500 mm/s, no fan, to the goal and back; 3 to the
goal only; 4 its search at 1000 mm/s with its fan; 8 its slalom search, then its fastest run (Dijkstra, 2 m/s turns,
6 m/s straights, its fan at 70 %); 10 its contest run: its fan's search, the unknown walls on the fastest routes
looked at, then its fastest run.
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as K   # noqa: E402
from .robot import KRobot   # noqa: E402

NUMBERS = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12)


class KRun(Runner):
    def __init__(self, r, a):
        super().__init__(r, a, 'KOGUMA-CHAN Mk3 (Tokoro0917)', led=r.led, max_s=400)
        self.started = self.goal = None
        self.out = self.over = False
        self.idle_ms = 0

    def watch(self):
        r = self.r
        driven = r.fw.motor(0)[0] or r.fw.motor(1)[0]
        if self.started is None:
            if driven:
                self.started = self.now()
                print(f'[{self.now():7.2f}] it goes')
            return
        target = (r.fw.var('G_Gool_X'), r.fw.var('G_Gool_Y'))
        if target != (0, 0):
            self.out = True                     # its search's way out (its goal set in the maze's middle)
        if self.goal is None and self.out and target == (0, 0):
            self.goal = self.now()
            print(f'[{self.now():7.2f}] at the goal, {self.now() - self.started:.1f} s after it went; back to the start')
        self.idle_ms = 0 if driven else self.idle_ms + 1
        if self.idle_ms >= 300 and not self.over:
            self.over = True
            fs = ' (its fail-safe stopped it)' if r.fw.lib.Failsafe_Flag() else ''
            print(f'[{self.now():7.2f}] its run over{fs} at {[round(v) for v in r.pose()]}, cell '
                  f'({r.fw.var("G_Robot_MAZE_X")}, {r.fw.var("G_Robot_MAZE_Y")})')

    def say(self, text):
        if text.startswith('a hand in front'):
            mode, number = self.r.shows()
            text += f' (its LEDs: mode {mode}, No.{number})'
            if (mode, number) != (0, self.a.number):
                print(f'[{self.now():7.2f}] its LEDs show mode {mode}, No.{number}, not mode 0, No.{self.a.number}')
        super().say(text)


def main(argv=None):
    p = parser('ratasim koguma', __doc__)
    p.add_argument('--number', type=int, default=1, choices=NUMBERS, help='its mode 0 number (default 1)')
    add_common_args(p, max_s=400)
    a = p.parse_args(argv)
    run = KRun(KRobot(Maze.load(maze_path(a.maze)), seed=a.seed), a)
    run.start(K.start((0, 0), 0.0, a.number))
    run.run(1500, fast=True)
    print(f'[{run.now():7.2f}] started: {run.started is not None}')
    if run.rec:
        run.rec.status = f'mode 0, No.{a.number}: searching'
    while run.r.fw.time_ms() < a.max_s * 1000 and (run.console or not run.over):
        if not run.run(100 if run.console else 500):
            break
        if run.rec and run.goal is not None:
            run.rec.status = f'mode 0, No.{a.number}: back to the start'
    run.run(1000, fast=True)
    seen, wrong = run.r.map_errors()
    print(f'its map: {seen} walls and openings seen, ' + (f'{len(wrong)} wrong: ' + ', '.join(
        f'({x},{y}) {side} {"wall" if wall else "open"}' for x, y, side, wall in wrong) if wrong else 'all right'))
    run.end()


if __name__ == '__main__':
    sys.exit(main())
