"""Miniskybot 2 (Obijuan) in the simulator."""

# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Miniskybot', maker='Obijuan', chip='ATmega328 · 1 ultrasonic · hacked servos',
    about='Miniskybot 2 in a maze',
    order=100,
    needs=['external/Miniskybot'],
    dirs={'MINISKYBOT_FW_DIR': '', 'MINISKYBOT_DIR': 'external/Miniskybot'},
    modes=[('ratasim miniskybot', 'its only program: straight on to a wall, turns by time to an open way')],
    check=dict(args=[], short_s=10, reference_s=25, started='it says: go'),
)
