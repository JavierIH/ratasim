"""KERISE v1 in the simulator, in the classic maze: switched on in the start cell, its speed picked with its button
(wheels still: 600 mm/s) and started with a hand in front of its front sensors, as its firmware asks; then its
MazeSolver: its search to the goal and back to the start, then its fast runs. Optionally records a video.

    ratasim kerise [--maze oshwdem2026] [--headless] [--record out.mp4] [--max-s N] [--echo]
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as K   # noqa: E402
from .robot import KRobot   # noqa: E402


class KRun(Runner):
    HALTED = 'firmware fault'

    def __init__(self, r, a):
        super().__init__(r, a, 'KERISE v1 (kerikun11)', led=r.led, max_s=300)
        self.started, self.back, self.fast_runs = False, False, 0

    def heard(self, line):
        if line.startswith('Action: start_step') and not self.started:
            self.started = True
            print(f'{self.stamp()} its search started')
        elif line.startswith('maze_backup'):
            print(f'{self.stamp()} its search at the goal, at {[round(v) for v in self.r.pose()]}')
        elif line.startswith('agent.calcRunSequence') and not self.back:
            self.back = True
            print(f'{self.stamp()} its search back to the start, at {[round(v) for v in self.r.pose()]}')
        elif line.startswith('runSequence.size()'):
            self.fast_runs += 1
            print(f'{self.stamp()} its fast run {self.fast_runs}')
        elif line.startswith(('Battery Low', 'Release Emergency')) or 'Calibration' in line:
            print(f'{self.stamp()} {line.strip()}')


def main(argv=None):
    p = parser('ratasim kerise', __doc__)
    add_common_args(p, max_s=300)
    a = p.parse_args(argv)
    run = KRun(KRobot(Maze.load(maze_path(a.maze)), seed=a.seed), a)
    run.start(K.start((0, 0), 0.0))
    print(f'{run.stamp()} started: {run.started}')
    if run.rec:
        run.rec.status = 'its search: to the goal and back, then its fast runs'
    run.until()
    run.end()


if __name__ == '__main__':
    sys.exit(main())
