# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Ratatron', maker='JavierIH', chip='STM32F103 · 4 Sharp IR · no gyro',
    about='Ratatron in a maze',
    order=10,
    needs=['external/ratatron'],
    dirs={'RATATRON_DIR': 'external/ratatron'},
    modes=[('ratasim ratatron', 'mode 1: the search, to the goal and back, mapping (saved in its flash)'),
           ('ratasim ratatron --race 1', 'race 2.1: left wall follower'),
           ('ratasim ratatron --race 2', 'race 2.2: right wall follower'),
           ('ratasim ratatron --race 3', 'race 2.3: on the saved map, no curves'),
           ('ratasim ratatron --race 4', 'race 2.4: on the saved map, FAST 800 CURVE 300'),
           ('ratasim ratatron --race 5', 'race 2.5: on the saved map, FAST 900 CURVE 400'),
           ('ratasim ratatron --race 6', 'race 2.6: on the saved map, FAST 900 CURVE 480'),
           ('ratasim ratatron --erase-flash', 'the search with blank flash (no saved map)'),
           ('ratasim ratatron --console', 'not started: only its console (MODE, START, :select, :start ...)')],
    matrix=[('search', ['--speed', '0', '--no-pty', '--erase-flash'], 600, True)]
           + [(f'race{n}', ['--speed', '0', '--no-pty', '--race', str(n)], 300, True, 'search') for n in (3, 4, 5, 6)],
    flash=True,
    check=dict(args=['--speed', '0', '--no-pty', '--erase-flash', '--flash', '{tmp}/flash.bin'], short_s=12,
               reference_s=30),
)
