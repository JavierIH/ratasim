# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='KERISE v1', maker='kerikun11', chip='STM32F405 · 4 IR · gyro',
    about='KERISE v1 in a classic maze',
    order=110,
    needs=['external/kerise-v1'],
    dirs={'KERISE_DIR': 'external/kerise-v1'},
    modes=[('ratasim kerise', 'its MazeSolver at 600 mm/s: search to the goal and back, then its fast runs')],
    matrix=[('search', [], 300, True)],
    check=dict(args=[], short_s=10, reference_s=30, started='started: True'),
)
