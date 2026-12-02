"""NezumiBot in the simulator: boots its firmware (its wall follower, at its makers' last commit with it: 64a2f35) and
starts it as its makers do: held in the air, a hand at its left or right sensor picks the "party" (it swaps hands
every 3 s after 15 s) and then the wall it follows; put down in the start cell, its start/stop module's START (its
remote) starts it 2 s later.

    ratasim nezumibot [--maze oshwdem2026] [--hand left|right] [--party] [--headless] [--record out.mp4] [--max-s N]
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as N   # noqa: E402
from .robot import NRobot   # noqa: E402


def main(argv=None):
    p = parser('ratasim nezumibot', __doc__)
    p.add_argument('--hand', choices=('left', 'right'), default='left', help='the wall it follows')
    p.add_argument('--party', action='store_true', help='swap hands every 3 s after 15 s')
    add_common_args(p, max_s=60, seed=False, what='the firmware')
    a = p.parse_args(argv)
    run = Runner(NRobot(Maze.load(maze_path(a.maze))), a, 'NezumiBot (OPRobots)', max_s=60)
    run.start(N.start(a.hand, a.party))
    run.say(f'following the {a.hand} wall' + (', party on' if a.party else ''))
    print(f'{run.stamp()} started: {run.r.fw.global_bool("iniciado")}')
    run.until()
    run.end()


if __name__ == '__main__':
    sys.exit(main())
