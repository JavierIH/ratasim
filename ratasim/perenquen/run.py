"""Perenquen in the simulator: boots its firmware (its last commit's: a command line over Bluetooth and a wall
follower, `start left|right <gain>`) and starts it as its maker did: in its start cell, the command typed in a terminal
(it reads its diagonal sensors there), then a hand in front of both front sensors, taken away.

    ratasim perenquen [--maze oshwdem2026] [--side right|left] [--gain 30] [--speed N] [--headless] [--record out.mp4] [--max-s N]

--speed: `traj_speed distance N` first (its units: 10 encoder counts a millisecond, 1000 = 1.96 m/s; it boots at 400,
0.78 m/s). Its notes in commands_mainboard.c: "OK speed 1000 gain 100", "OK speed 1500 gain 200"; its last commit:
"works fine with start gain 30". --console: the terminal is its command line afterwards (Ctrl-D to stop).
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as P   # noqa: E402
from .robot import PRobot   # noqa: E402


class PRun(Runner):
    LOG_LINES = False
    ECHO = ''

    def halted(self):
        return f'firmware {"reset" if self.r.fw.state == 1 else "halted"}'


def main(argv=None):
    p = parser('ratasim perenquen', __doc__)
    p.add_argument('--side', choices=('left', 'right'), default='right', help='the wall it keeps to')
    p.add_argument('--gain', type=int, default=30)
    p.add_argument('--speed', type=int, help='traj_speed distance N before starting')
    add_common_args(p, max_s=60, seed=False, what='the firmware')
    a = p.parse_args(argv)
    run = PRun(PRobot(Maze.load(maze_path(a.maze))), a, 'Perenquen (supernudo)', max_s=60)
    run.start(P.start(a.side, a.gain, a.speed))
    run.say(f'keeping to the {a.side} wall, gain {a.gain}')
    run.until()
    run.end()


if __name__ == '__main__':
    sys.exit(main())
