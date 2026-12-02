"""Miniskybot 2 in the simulator, (config.py, fw/miniskybot/miniskybot.ino): switched on in the start cell, its button pressed, it goes straight on until its
ultrasonic ranger sees a wall near ahead, stops in the middle of that cell and turns, by time, to a way that is open,
trying first one side and then the other at each cell it turns in.

    ratasim miniskybot [--maze oshwdem2026] [--headless] [--record out.mp4] [--max-s N] [--echo]
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from .. import config as RC   # noqa: E402
from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as S   # noqa: E402
from .robot import MRobot   # noqa: E402


class MRun(Runner):
    HALTED = 'its program stopped'
    LOG_LINES = False

    def __init__(self, r, a):
        super().__init__(r, a, 'Miniskybot 2 (Obijuan)', led=r.led, max_s=120)
        self.cells = set()
        self.turns = {'right': 0, 'left': 0, 'back': 0, 'stuck': 0}

    def echo_line(self, line):
        pass                # heard() says it, where it was

    def heard(self, line):
        line = line.strip()
        if line in self.turns:
            self.turns[line] += 1
        if self.echo or line in ('go', 'Miniskybot: press its button'):
            self.say(f'it says: {line}' + (f' at {[round(v) for v in self.r.pose()]}' if self.echo else ''))

    def watch(self):
        r = self.r
        x, y, _ = r.pose()
        self.cells.add((int(x // RC.CELL_MM), int(y // RC.CELL_MM)))
        if r.toppled():
            print(f'{self.stamp()} toppled at {[round(v) for v in r.pose()]}')
            return False


def main(argv=None):
    p = parser('ratasim miniskybot', __doc__)
    add_common_args(p, max_s=120, what='its program')
    a = p.parse_args(argv)
    run = MRun(MRobot(Maze.load(maze_path(a.maze)), seed=a.seed), a)
    run.start(S.start())
    run.say('its program: straight on to a wall, turns to an open way')
    run.until()
    t = run.turns
    print(f'turns: {t["right"]} right, {t["left"]} left, {t["back"]} back; {t["stuck"]} stuck; '
          f'{len(run.cells)} cells visited')
    run.end()


if __name__ == '__main__':
    sys.exit(main())
