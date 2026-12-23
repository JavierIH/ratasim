# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Ocelli', maker='Kuwamai', chip='STM32F405 · 4 IR · gyro · 4 wheels',
    about='Ocelli in a classic maze',
    order=140,
    needs=['external/ocelli'],
    dirs={'OCELLI_DIR': 'external/ocelli'},
    modes=[('ratasim ocelli --mode 1', 'its search to its test goal (2, 5), 0.3 m/s'),
           ('ratasim ocelli --mode 2', 'its search to its test goal (0, 5), 0.3 m/s'),
           ('ratasim ocelli --mode 3', "its search to (7, 7), a cell of the maze's goal, 0.7 m/s (default)"),
           ('ratasim ocelli --mode 4', 'the same at 1.0 m/s'),
           ('ratasim ocelli --mode 5', 'the same at 1.2 m/s'),
           ('ratasim ocelli --mode 6', 'its test: five cells straight'),
           ('ratasim ocelli --mode 7', 'its test: four 90 deg turns left on the spot (8: right)'),
           ('ratasim ocelli --mode 9', 'its test: three and a half cells, stopping (10: not stopping)')],
    matrix=[(f'mode{m}', ['--mode', str(m)], 200, True) for m in (3, 4, 5)],
    check=dict(args=[], short_s=10, reference_s=25, started='it goes'),
)
