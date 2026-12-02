"""UKMARSBOT in the simulator: boots mazerunner-core as Peter Harrison's ORION, set for a UK contest (the goal at
(7, 7); config.py says which commit and why) and starts it as there: backed up to the start cell's back wall,
switched on with its button held (its maze map cleared), its function switches set and its button pressed, a hand
in front of its left front sensor. Function 2 (default): its search, to the goal and back to the start, mapping the
maze; 3: a left wall follower to the goal.

    ratasim ukmarsbot [--maze oshwdem2026] [--function 2] [--headless] [--record out.mp4] [--max-s N] [--echo]

--console: the terminal is its serial command line afterwards (its CLI: ? for help; Ctrl-D to stop).
"""
import os
import re
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as U   # noqa: E402
from .robot import URobot   # noqa: E402

FUNCTIONS = {2: 'its search: to the goal and back to the start', 3: 'its wall follower: the left wall to the goal'}
SAYS = {'Off we go': 'it says: Off we go...'}


class URun(Runner):
    HALTED = 'its firmware stopped'
    LOG_LINES = False
    ECHO = ''

    def __init__(self, r, a):
        super().__init__(r, a, 'UKMARSBOT (UKMARS) running mazerunner-core', led=r.led, max_s=240)
        self.done = 0                   # its runs' ends ("Arrived!")

    def heard(self, line):
        for said in re.findall(r'(Off we go|Arrived!|ERR[^\r\n]*)', line):
            self.done += said == 'Arrived!'
            self.say(f'it says: Arrived! ({self.done})' if said == 'Arrived!' else SAYS.get(said, said))


def main(argv=None):
    p = parser('ratasim ukmarsbot', __doc__)
    p.add_argument('--function', type=int, default=2, choices=sorted(FUNCTIONS), help='its function switches')
    add_common_args(p, max_s=240)
    a = p.parse_args(argv)
    run = URun(URobot(Maze.load(maze_path(a.maze)), seed=a.seed), a)
    run.start(U.start(a.function))
    run.say(f'function {a.function}: {FUNCTIONS[a.function]}')
    runs = 2 if a.function == 2 else 1
    if run.until(lambda: run.done >= runs and not run.rec) and run.done >= runs and not run.console and not run.rec:
        run.run(1000)
        run.say('its run is over')
    run.end()


if __name__ == '__main__':
    sys.exit(main())
