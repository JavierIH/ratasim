# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Starter', maker='you', chip="ratasim's minimal HAL · 4 IR · gyro",
    about='your own firmware on a minimal HAL (hal.h), in a ready-made robot',
    order=5,
    needs=[],
    dirs={'STARTER_FW_DIR': ''},
    modes=[('ratasim starter', 'its example firmware, a left wall follower (fw/example)'),
           ('ratasim starter --fw solver', 'its other example: it searches the maze, comes back and races (fw/solver)'),
           ('ratasim starter --fw DIR', 'your firmware: the .c and .cpp files in DIR, written against fw/hal.h'),
           ('ratasim starter --fw sketch', "an Arduino sketch (fw/sketch); yours, with its wiring.h: --fw DIR")],
    matrix=[('fw', [], 240, True)],
    check=dict(args=['--echo'], short_s=15, reference_s=30, started='| go'),
)
