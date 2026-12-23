# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='MMkit', maker='UTAD, Globaltronic · Peter Harrison', chip='ATmega32U4 · 4 IR · steppers',
    about='the MMkit (steppers) running PORTed in a classic maze',
    order=150,
    needs=['external/ported-micromouse'],
    dirs={'PORTED_DIR': 'external/ported-micromouse'},
    modes=[('ratasim mmkit',
            'its selector at RUN: its search to the goal and back, then its two runs (in-place, smooth turns)'),
           ('ratasim mmkit --search-only', 'its selector at SEARCH: its search to the goal and back only'),
           ('ratasim mmkit --goal X Y', "its goal another cell (its code's, set at build time)")],
    matrix=[('run', [], 500, True)],
    check=dict(args=[], short_s=6, reference_s=30, started='it goes: its search'),
)
