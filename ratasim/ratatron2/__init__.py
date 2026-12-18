# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Ratatron II', maker='JavierIH', chip='STM32F446 · 4 IR · gyro · fan · 4 wheels',
    about='Ratatron II in a maze: its model only (its firmware not yet)',
    order=120,
    modes=[('ratasim ratatron2', 'its model only (no firmware yet): in the start cell, motors off'),
           ('ratasim ratatron2 --leds 0b111111', 'its tail LEDs lit as a mask'),
           ('ratasim ratatron2 --image out.jpg', 'a picture of it, no window')],
)
