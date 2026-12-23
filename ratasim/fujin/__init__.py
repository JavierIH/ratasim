# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Fujin', maker='Team Raiju', chip='STM32G474 · 4 IR · gyro · fan',
    about='Fujin in a maze',
    order=70,
    needs=['external/fujin'],
    dirs={'FUJIN_DIR': 'external/fujin'},
    modes=[('ratasim fujin', 'search, slow: 0.3 m/s, no fan; to the goal and back'),
           ('ratasim fujin --mode medium', 'search, medium speeds, fan on'),
           ('ratasim fujin --mode fast', 'search, fast speeds, fan on'),
           ('ratasim fujin --run',
            'search, then a speed run on the map it saved (--run-speed slow|medium|fast|super, --run-mode '
            'smooth|diagonals|time; --backup: the map saved at the goal)'),
           ('ratasim fujin --known --run-speed slow',
            'no search: the maze written in its EEPROM, then its speed run'),
           ('ratasim fujin --console',
            "then its Bluetooth: b1, b2, b1long, stop, maze ... (its app's commands) or a packet in hex")],
    matrix=([(f'search-{m}', ['--mode', m], 400, True) for m in ('slow', 'medium', 'fast')]
           + [(f'run-{s}', ['--run', '--mode', 'medium', '--run-speed', s, '--run-mode', 'diagonals'], 500, True)
              for s in ('slow', 'medium')]
           + [(f'known-{s}-{k}', ['--known', '--run-speed', s, '--run-mode', k], 90, True)
              for s in ('slow', 'medium', 'fast', 'super') for k in ('diagonals', 'smooth')]),
    check=dict(args=[], short_s=16, reference_s=35, started='started: True'),
)
