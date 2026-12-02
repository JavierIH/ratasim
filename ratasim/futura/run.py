"""Futura in the simulator: its kit's firmware template (FuturaProject.zip, as its page gives it) with its page's
controller sample (controller-sample.c) and a main routine of ratasim's for it (fw/main.c), on its simulated
STM32F405. A beep, "run " on its display, then cells one after another with the sample's moveOneCell() (its speed
profile and PD controller each millisecond, its encoders and its side IR pairs' error as feedback, 0.5 m/s), to a
wall seen by its front pairs, where it stops in the cell's middle and looks for the way on: a pivot left (its
lecture's guide: the gyro's angle ends it), then right, then back. Its serial port prints each cell, wall and pivot.
In the OSHWDEM 2026 maze it goes up the west column (ten cells), round the north-west corner and along the north
rows; from 33 s on it runs to and fro between two dead ends of the north row, (1,14) and (6,13).

    ratasim futura [--maze oshwdem2026] [--headless] [--record out.mp4] [--max-s N] [--echo]
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as F   # noqa: E402
from .robot import FRobot   # noqa: E402


class FRun(Runner):
    LOG_LINES = False
    ECHO = ''               # its lines as it prints them (tests/robots.py reads them)

    def __init__(self, r, a):
        super().__init__(r, a, 'Futura (Green Ye, UCLA IEEE)', max_s=60)
        self.display, self.buzzer = None, False
        self.lines = 0

    def halted(self):
        return f'firmware {"reset" if self.r.fw.state == 1 else "halted"}'

    def output(self, out):
        self.lines += out.count('\n')
        super().output(out)

    def watch(self):
        r = self.r
        if r.fw.buzzing() != self.buzzer:
            self.buzzer = r.fw.buzzing()
            self.say('its buzzer ' + ('on' if self.buzzer else 'off'))
        text = r.fw.display()
        if text.strip() and text != self.display:
            self.display = text
            self.say(f'its display: "{text}"')


def main(argv=None):
    p = parser('ratasim futura', __doc__)
    add_common_args(p, max_s=60)
    a = p.parse_args(argv)
    run = FRun(FRobot(Maze.load(maze_path(a.maze)), seed=a.seed), a)
    run.start(F.start((0, 0), 0.0))
    run.until()
    print(f'its serial port: {run.lines} lines')
    run.end()


if __name__ == '__main__':
    sys.exit(main())
