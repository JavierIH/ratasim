# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='NezumiBot', maker='OPRobots', chip='STM32F401 · 4 Sharp IR · N20 motors',
    about='NezumiBot in a maze',
    order=40,
    needs=['external/NezumiBot'],
    dirs={'NEZUMIBOT_DIR': 'external/NezumiBot'},
    modes=[('ratasim nezumibot', 'left wall follower'),
           ('ratasim nezumibot --hand right', 'right wall follower'),
           ('ratasim nezumibot --party', '"party": swaps hands every 3 s after 15 s')],
    matrix=[(hand, ['--hand', hand], 300, False) for hand in ('left', 'right')],
    check=dict(args=['--hand', 'left'], short_s=11, reference_s=30, started='started: True'),
)
