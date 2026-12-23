# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='ZoroBot3', maker='OPRobots', chip='STM32F405 · 4 IR · gyro · fan',
    about='ZoroBot3 in a maze',
    order=20,
    needs=['external/ZoroBot3'],
    dirs={'ZOROBOT3_DIR': 'external/ZoroBot3'},
    modes=[('ratasim zorobot', 'exploration only (complete, time floodfill)'),
           ('ratasim zorobot --run', 'EXPLORE & RUN: exploration, then the speed run (speed 5, haki)'),
           ('ratasim zorobot --run --speed N',
            'speed run at N: 0 explore, 1 normal, 2 medium, 3 fast, 4 super, 5 haki'),
           ('ratasim zorobot --known --speed N',
            'only the speed run, on the maze in its EEPROM (its left hand start)'),
           ('  --explore-type N', '0 to the goal, 1 and back home, 2 complete (default)'),
           ('  --floodfill N', '0 basic, 1 diagonal, 2 time (default)'),
           ('  --solve N', 'speed run: 1 diagonals (default), 0 standard (90 and 180 deg turns)')],
    matrix=[(f'run{s}', ['--run', '--speed', str(s)], 500, True) for s in (1, 2, 3, 4, 5)]
           + [(f'known{s}', ['--known', '--speed', str(s)], 40, True) for s in (1, 2, 3, 4, 5)],
    check=dict(args=[], short_s=14, reference_s=30, started='started: True'),
)
