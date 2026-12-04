"""The MMkit in the simulator, running Peter Harrison's PORTed firmware: switched on in the start cell, its axle 40 mm
behind its middle (its hand start's move to it), its selector set, its button pressed and a hand in front of its right
front sensor, as its maker starts it; then its search to the goal and back, and (its selector's SEL1 high, the default)
its two runs, each after a hand: in-place turns, then smooth turns. Optionally records a video.

    ratasim mmkit [--maze oshwdem2026] [--search-only] [--headless] [--record out.mp4] [--max-s N] [--echo]

Its goal is in its code (maze.h's GOAL, its makers' test maze's (2, 2)): here the classic maze's (7, 7), set in a
copy of its sources at build time (--goal X Y: another cell).
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from ..start import play   # noqa: E402
from . import config as M   # noqa: E402
from .robot import MRobot   # noqa: E402

SAYS = {'searching to: 0': 'its search at the goal: back to the start', 'Maze is searched': 'its search over',
        'Running in place': 'its run with turns on the spot', 'Running smooth': 'its run with smooth turns',
        'Returning': 'its run at the goal: back to the start', 'Done': 'back at the start',
        'Finished': 'back at the start: finished'}


class MRun(Runner):
    LOG_LINES = False
    ECHO = ''
    HALTED = 'its firmware stopped'

    def __init__(self, r, a):
        super().__init__(r, a, "MMkit (UTAD, Globaltronic) running PORTed (Peter Harrison)", led=r.led, max_s=600)
        self.waiting = False        # it waits for a hand (waitForStart)
        self.finished = False
        self.searching = False

    def heard(self, line):
        line = line.strip()
        if line.startswith('searching to:') and not self.searching:
            self.searching = True
            self.say('it goes: its search')
        for k, text in SAYS.items():
            if line.startswith(k):
                self.say(text)
        if line.startswith(('waiting inplace for start', 'waiting for smooth run start')):
            self.waiting = True
        if line.startswith(('Finished', 'Arrived at home')):      # its whole run; its search only (testSearcher)
            self.finished = True


def main(argv=None):
    p = parser('ratasim mmkit', __doc__)
    p.add_argument('--search-only', action='store_true', help='its selector\'s SEL1 low: its search there and back only')
    p.add_argument('--goal', type=int, nargs=2, default=(7, 7), metavar=('X', 'Y'), help='its goal cell (default 7 7)')
    add_common_args(p, max_s=600, what='its firmware')
    a = p.parse_args(argv)
    goal = a.goal[0] * 16 + a.goal[1]
    r = MRobot(Maze.load(maze_path(a.maze)), seed=a.seed, goal=goal, run=not a.search_only)
    run = MRun(r, a)
    r.put_down((0, 0), 0.0)
    run.start(M.start(not a.search_only))
    while r.fw.time_ms() < a.max_s * 1000 and not run.finished:
        if run.waiting:
            run.waiting = False
            run.run(1000, fast=True)
            play(r, M.hand_start(), lambda ms: run.run(ms, fast=True), run.say)
        if not run.run(100 if run.console else 500):
            break
    if run.finished:
        run.run(1000, fast=True)
    lost = r.lost_steps()
    print(f'its steps lost: left {lost["l"]:.1f}, right {lost["r"]:.1f} (full steps, its wheels behind their steps)')
    run.end()


if __name__ == '__main__':
    sys.exit(main())
