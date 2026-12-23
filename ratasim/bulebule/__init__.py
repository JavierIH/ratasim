# What it is, for the rest of ratasim (ratasim/registry.py)
ROBOT = dict(
    name='Bulebule', maker='Bulebots', chip='STM32F103 · 4 IR · gyro · 4 wheels',
    about='Bulebule in a maze',
    order=60,
    needs=['external/bulebule', 'external/bulebule/src/mmlib', 'external/bulebule/src/printf'],
    dirs={'BULEBULE_DIR': 'external/bulebule'},
    modes=[('ratasim bulebule', 'exploration: to the centre and back, the path saved in its flash'),
           ('ratasim bulebule --run', 'a run on the saved path, there and back (up to 2 m/s)'),
           ('ratasim bulebule --force-steps N',
            "its force menu: 0.1 N + 0.05 a press (3: 0.25 N, its boot's); exploring speed follows"),
           ('ratasim bulebule --erase-flash', 'exploration, the saved path forgotten first'),
           ('ratasim bulebule --console', 'then its command line (battery, move ..., set ...)')],
    matrix=[('search', ['--erase-flash'], 300, True), ('run', ['--run'], 60, True, 'search')],
    flash=True,
    check=dict(args=['--erase-flash', '--flash', '{tmp}/flash.bin'], short_s=23, reference_s=35, started='exploring'),
)
