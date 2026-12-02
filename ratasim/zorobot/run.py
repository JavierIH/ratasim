"""ZoroBot3 in the simulator: boots its firmware, picks the run in its menu (buttons), starts it with a hand in front
of a sensor as on the real robot, and runs it in a maze; optionally records a video.

    ratasim zorobot [--maze oshwdem2026] [--speed 0..5] [--explore-type 0..3] [--floodfill 0..2] [--run]
                [--solve 0|1] [--known] [--headless] [--record out.mp4] [--max-s N]

--run: EXPLORE & RUN (explore, then the speed run at --speed); else only the exploration. --known: only the speed
run, the maze in its EEPROM as its exploration would leave it. Its menu by default as its
makers ran it at OSHWDem 2026: explore complete, time-based floodfill, diagonals, speed 5 (haki).
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as Z   # noqa: E402
from .robot import ZRobot   # noqa: E402


RACE_GAP_MS = 1500


class ZRun(Runner):
    def __init__(self, r, a):
        super().__init__(r, a, 'ZoroBot3 (OPRobots)', led=r.fw.rgb, max_s=400)
        self.started = self.ended = self.race = False
        self.off_since = None   # its race stopped since (ms): over once stopped RACE_GAP_MS (an explore complete's
                                # end stops it while it saves its maze, then starts its speed run)

    def watch(self):
        r = self.r
        self.race = r.fw.race_started()
        self.started = self.started or self.race
        if self.race or not self.started:
            self.off_since = None
        elif self.off_since is None:
            self.off_since = r.fw.time_ms()
        if self.off_since is not None and r.fw.time_ms() - self.off_since >= RACE_GAP_MS and not self.ended:
            self.ended = True
            print(f'[{self.off_since / 1000:7.2f}] race over at {[round(v) for v in r.pose()]}')

    def fast(self, fast):
        return not self.race        # its video at 8x but in its race


def main(argv=None):
    p = parser('ratasim zorobot', __doc__)
    p.add_argument('--speed', type=int, default=5,
                   help='run speed of its menu: 0 explore .. 5 haki (its makers\' at OSHWDem 2026)')
    p.add_argument('--explore-type', type=int, default=2, choices=range(4),
                   help='0 to the goal, 1 and back home, 2 complete (its makers\'), 3 endless (to random cells)')
    p.add_argument('--floodfill', type=int, default=2, choices=range(3), help='0 basic, 1 diagonal, 2 time (its makers\')')
    p.add_argument('--solve', type=int, default=1,
                   help='its speed run: 1 diagonals (as its makers run it), 0 standard (turns of 90 and 180 deg)')
    p.add_argument('--run', action='store_true', help='explore, then the speed run')
    p.add_argument('--known', action='store_true', help='only its speed run, the maze in its EEPROM as a complete '
                   'exploration leaves it')
    add_common_args(p, max_s=400, what='the firmware')
    a = p.parse_args(argv)
    menu = (a.speed, 0, a.explore_type, a.floodfill, 1, a.solve, 2)
    run = ZRun(ZRobot(Maze.load(maze_path(a.maze)), menu=menu, seed=a.seed, known=a.known), a)
    run.start(Z.start(a.run, a.known))
    print(f'{run.stamp()} started: {run.r.fw.race_started()}')
    if run.rec:
        run.rec.status = 'its speed run' if a.known else 'exploring' + (' then running' if a.run else '')
    run.until(lambda: run.ended and run.r.fw.time_ms() > 0)
    run.run(2000, fast=True)
    run.end()


if __name__ == '__main__':
    sys.exit(main())
