# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Starter', maker='you', chip="ratasim's minimal HAL · 4 IR · gyro",
    about='your own firmware on a minimal HAL (hal.h), in a ready-made robot',
    order=5,
    needs=[],
    dirs={'STARTER_FW_DIR': ''},
    modes=[('ratasim starter', 'the example firmware: a left wall follower (starter/fw/example)'),
           ('ratasim starter --fw DIR', 'your firmware: the .c files in DIR, written against starter/fw/hal.h')],
    matrix=[('fw', [], 120, True)],
    check=dict(args=['--echo'], short_s=15, reference_s=30, started='| go'),
)
