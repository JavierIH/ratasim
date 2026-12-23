# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Perenquén', maker='supernudo', chip='dsPIC33EP512MC806 · 4 IR · gyro · 4 wheels',
    about='Perenquen in a maze',
    order=50,
    needs=['external/perenquen', 'external/aversive4dspic'],
    dirs={'PERENQUEN_DIR': 'external/perenquen', 'AVERSIVE_DIR': 'external/aversive4dspic'},
    modes=[('ratasim perenquen', 'right wall follower, gain 30, its boot speed (400: 0.78 m/s)'),
           ('ratasim perenquen --side left', 'left wall follower'),
           ('ratasim perenquen --speed 1000 --gain 100', 'faster: 1000 = 1.96 m/s (its notes: 1000/100, 1500/200)'),
           ('ratasim perenquen --console', 'then its command line (start, traj_speed ...)')],
    matrix=[(side, ['--side', side], 500, False) for side in ('left', 'right')],
    check=dict(args=['--side', 'right', '--gain', '30'], short_s=8, reference_s=25, started='keeping to the'),
)
