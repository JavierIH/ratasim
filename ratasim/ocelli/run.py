"""Ocelli in the simulator: switched on in the start cell, its mode picked with its switch SW0 and started with SW1, as
its maker does (its LEDs lit 4 s, then it goes); then its search with the adachi method to the goal of its mode, where
it stops. Optionally records a video.

    ratasim ocelli [--maze oshwdem2026] [--mode 3] [--headless] [--record out.mp4] [--max-s N]

--mode: its firmware's (main.c): 1 and 2 its searches to its test goals (2, 5) and (0, 5) at 0.3 m/s; 3, 4 and 5 to
(7, 7), a cell of the classic maze's goal, at 0.7, 1.0 and 1.2 m/s; 6 to 10 its tests (straights, turns on the spot).
It has no fast run. Its goal is in its code: a maze whose goal is elsewhere is not its.
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as O   # noqa: E402
from .robot import ORobot   # noqa: E402

STILL_MS = 1500             # its search over: its motors off this long, at its goal
STUCK_MS = 3000             # or against a wall this long


class ORun(Runner):
    def __init__(self, r, a):
        super().__init__(r, a, 'Ocelli (Kuwamai)', led=r.led, max_s=240)
        self.mode = a.mode
        self.went = None
        self.cell = None
        self.idle_ms = self.stuck_ms = 0
        self.over = False

    def watch(self):
        r = self.r
        driven = r.fw.motor(0)[0] or r.fw.motor(1)[0]
        if self.went is None:
            if driven:
                self.went = self.now()
                print(f'{self.stamp()} it goes')
            return
        x, y, _ = r.fw.position()
        if (x, y) != self.cell:
            self.cell = (x, y)
        self.idle_ms = 0 if driven else self.idle_ms + 1
        hit = r.crashed()
        self.stuck_ms = self.stuck_ms + 1 if hit else 0
        goal = O.GOALS.get(self.mode)
        if self.over:
            return
        if self.idle_ms >= STILL_MS:
            self.over = True
            at = 'at its goal ' if goal and (x, y) == goal else ''
            print(f'{self.stamp()} its run over {at}in cell ({x}, {y}) by its count, at '
                  f'{[round(v) for v in r.pose()]}')
        elif self.stuck_ms >= STUCK_MS:
            self.over = True
            print(f'{self.stamp()} stuck against {hit} in cell ({x}, {y}) by its count, at '
                  f'{[round(v) for v in r.pose()]}')


def main(argv=None):
    p = parser('ratasim ocelli', __doc__)
    p.add_argument('--mode', type=int, default=3, choices=sorted(O.MODES), help='its mode (default 3)')
    add_common_args(p, max_s=240)
    a = p.parse_args(argv)
    r = ORobot(Maze.load(maze_path(a.maze)), seed=a.seed)
    run = ORun(r, a)
    run.say('put down in its start cell, facing north')
    r.put_down((0, 0), 0.0)
    run.start(O.start(a.mode))
    if run.rec:
        run.rec.status = f'mode {a.mode}: {O.MODES[a.mode]}'
    run.until(lambda: run.over)
    seen, wrong = r.map_walls()
    print(f'its map: {seen} walls and openings seen, ' + (f'{len(wrong)} wrong: ' + ', '.join(
        f'({x},{y}) {side} {"wall" if wall else "open"}' for x, y, side, wall in wrong[:10]) if wrong else 'all right'))
    run.end()


if __name__ == '__main__':
    sys.exit(main())
