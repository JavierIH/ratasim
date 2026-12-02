"""Gamusino in the simulator: its sketch (src/gamusino/gamusino.ino) on its simulated ESP32. It boots into its menu,
worked with its wheels (config.py, OPTIONS); started as its maker starts it: switched on, held up, its right wheel
flicked to the option, its left wheel flicked to run it, put down in the start cell facing the maze's first straight
(in the OSHWDEM 2026 maze, sixteen cells along its west wall). Option 6, the default: 1.62 m ahead at 1.6 m/s
steering to the point (1.62, 0) by its gyro and encoders, a brake, a 180 deg turn on the spot, a stop; then its menu
again. It reads its wall sensors only in its sensors' test (option 5).

    ratasim gamusino [--option N] [--maze oshwdem2026] [--headless] [--record out.mp4] [--max-s N] [--echo]
"""
import os
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')

from ..maze import Maze, maze_path   # noqa: E402
from ..runner import Runner, add_common_args, parser   # noqa: E402
from . import config as G   # noqa: E402
from .robot import GRobot   # noqa: E402


class GRun(Runner):
    HALTED = 'its sketch stopped'
    LOG_LINES = False
    ECHO = ''


def main(argv=None):
    p = parser('ratasim gamusino', __doc__)
    p.add_argument('--option', type=int, default=6, choices=sorted(G.OPTIONS),
                   help='its menu\'s option (default 6: its run; the others its tests)')
    add_common_args(p, max_s=30, what='its sketch')
    a = p.parse_args(argv)
    r = GRobot(Maze.load(maze_path(a.maze)), seed=a.seed)
    run = GRun(r, a, 'Gamusino (turmandreams)', led=r.led, max_s=30)
    cell = (0, 0)       # the start cell, facing north: the column along the maze's west wall (16 cells, 2.88 m)
    run.say(f'put down in cell {cell}, the start cell')
    steps = G.start(cell, 0.0, a.option)
    k = next(i for i, st in enumerate(steps) if st[0] == 'wheel' and st[1] == 'l') - 1   # its menu set: its LEDs
    run.start(steps[:k])
    on = G.option_from_leds(r.leds())
    run.say(f'its LEDs show option {on}')
    if on != a.option:
        print(f'its menu is at option {on}, not {a.option}')
    run.start(steps[k:])
    run.say(f'option {a.option}: {G.OPTIONS[a.option]}' + (' (red: it goes)' if a.option == 6 else ''))
    run.until()
    run.end()


if __name__ == '__main__':
    sys.exit(main())
