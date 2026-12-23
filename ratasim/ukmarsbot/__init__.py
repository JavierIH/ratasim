"""UKMARSBOT (UKMARS) running mazerunner-core in the simulator: ratasim ukmarsbot."""

# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='UKMARSBOT', maker='UKMARS', chip='ATmega328P · 4 IR · N20 motors',
    about='UKMARSBOT in a maze',
    order=90,
    needs=['external/ukmarsbot', 'external/mazerunner-core'],
    dirs={'MAZERUNNER_DIR': 'external/mazerunner-core', 'UKMARSBOT_DIR': 'external/ukmarsbot'},
    modes=[('ratasim ukmarsbot', 'function 2: its search, to the goal and back, mapping'),
           ('ratasim ukmarsbot --function 3', 'function 3: left wall follower to the goal'),
           ('ratasim ukmarsbot --console', 'then its serial command line (? for help)')],
    matrix=[('search', [], 400, True), ('left', ['--function', '3'], 400, True)],
    check=dict(args=[], short_s=9, reference_s=30, started='Off we go'),
)
