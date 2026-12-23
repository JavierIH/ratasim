"""Your own firmware in the simulator, without a simulated chip of your own: written against ratasim's minimal HAL
(ratasim/starter/fw/hal.h: motors, encoders, distance sensors, gyro, fan, battery, a button, a LED, a serial port, a
millisecond tick), in a ready-made robot (its numbers: ratasim/starter/config.py). By default its example, a left wall
follower (ratasim/starter/fw/example); --fw solver: the one that solves the maze (ratasim/starter/fw/solver). Put down
in the start cell, its button pressed.

    ratasim starter [--fw DIR] [--maze oshwdem2026] [--headless] [--record out.mp4] [--max-s N] [--echo]
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as S   # noqa: E402
from .robot import StarterRobot   # noqa: E402


def main(argv=None):
    p = parser('ratasim starter', __doc__)
    add_common_args(p, max_s=60)
    a = p.parse_args(argv)
    robot = StarterRobot(Maze.load(maze_path(a.maze)), seed=a.seed)
    led = lambda: (0.1, 0.9, 0.2) if robot.fw.led() else (0.15, 0.15, 0.15)
    run = Runner(robot, a, 'Starter (your firmware on hal.h)', led=led, max_s=60)
    run.start(S.start())
    run.until()
    run.end()


if __name__ == '__main__':
    sys.exit(main())
