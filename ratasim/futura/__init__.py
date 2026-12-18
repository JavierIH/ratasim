# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Futura', maker='Green Ye', chip='STM32F405 · 4 IR · gyro',
    about='Futura in a maze',
    order=80,
    modes=[('ratasim futura', 'its only program: cell by cell at 0.5 m/s, pivots at walls')],
    check=dict(args=[], short_s=6, reference_s=20, started='its display: "run "'),
)
