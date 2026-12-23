"""Every robot, in one place: each robot's package says what it is in its __init__.py, and the rest of ratasim (the
command line, its --help, the HUD, the submodules it needs, ratasim matrix, ratasim doctor, the tests) reads it here.

A robot's package (ratasim/ROBOT/, or one of your own outside this repository) declares, with no imports:

    ROBOT = dict(
        name='ZoroBot3', maker='OPRobots', chip='STM32F405 · 4 IR · gyro · fan',   # the HUD, the README's grid
        about='ZoroBot3 in a maze',             # its line in `ratasim help`
        order=20,                               # its place there (smaller first)
        needs=['external/ZoroBot3'],            # the submodules it needs (asked for when missing)
        dirs={'ZOROBOT3_DIR': 'external/ZoroBot3'},     # environment variables that its config.py reads, each a
                                                # folder in a submodule's place ('': of no submodule), its firmware's
                                                # first: --fw sets it (ratasim/firmware.py)
        modes=[('ratasim zorobot --run', 'exploration, then the speed run'), ...],   # `ratasim zorobot --help`
        matrix=[('run5', ['--run', '--speed', '5'], 500, True), ...],   # ratasim matrix: (name, its options,
                                                # simulated seconds at most, takes --seed); a fifth: the run whose
                                                # flash it goes on from (a speed run from its search's map)
        flash=False,                            # takes --flash FILE (ratasim matrix: one file a run)
        check=dict(args=[], short_s=14, reference_s=30, started='started: True'),   # tests/robots.py's short
    )                                           # check and tests/reference.py: its options ({tmp}: a temporary
                                                # folder), its seconds, what it prints once started

Only name is required. Its command is its package's name (`ratasim zorobot`), its runner its package's run.py
(main(), or run as __main__).

Where robots come from, in this order:
    ratasim/*/          the robots of this repository
    entry points        an installed package's ROBOT: in its pyproject.toml,
                        [project.entry-points."ratasim.robots"] mybot = "mybot" (the module with ROBOT)
    RATASIM_ROBOTS      folders of robots' packages, separated by ':' (RATASIM_ROBOTS=~/src/mybot: the package
                        mybot in ~/src/mybot; its modules import ratasim's as `from ratasim.runner import Runner`).
                        A command given such a folder in a robot's place (ratasim ~/src/mybot --run, ratasim matrix
                        out --robots zorobot,~/src/mybot) puts it there itself: adopt()
"""
import importlib
import os
import sys

from . import paths

DEFAULTS = dict(maker='', chip='', about='', order=1000, needs=[], dirs={}, modes=[], matrix=[], flash=False, check=None)
_ROBOTS = None


class Robot(dict):
    """A robot's ROBOT, its defaults filled in, with its slug (its command) and its package's module."""
    __getattr__ = dict.__getitem__

    def __init__(self, slug, module, declared):
        super().__init__(DEFAULTS, **declared)
        self['slug'], self['module'] = slug, module
        self['run'] = module + '.run'
        if not self['about']:
            self['about'] = f'{self["name"]} in a maze'


def _load(slug, module, where, found):
    try:
        declared = importlib.import_module(module).ROBOT
    except Exception as e:      # noqa: BLE001: a robot that fails to load is reported, not fatal to the others
        print(f'ratasim: the robot {slug!r} ({where}) did not load: {type(e).__name__}: {e}', file=sys.stderr)
        return
    if slug in found:
        print(f'ratasim: the robot {slug!r} ({where}) is already {found[slug].module}: ignored', file=sys.stderr)
        return
    found[slug] = Robot(slug, module, declared)


def _discover():
    found = {}
    for entry in sorted(os.listdir(paths.PACKAGE)):
        init = os.path.join(paths.PACKAGE, entry, '__init__.py')
        if os.path.isfile(init) and '\nROBOT = ' in open(init, encoding='utf-8').read():
            _load(entry, f'ratasim.{entry}', 'ratasim/' + entry, found)
    try:
        from importlib.metadata import entry_points
        for ep in entry_points(group='ratasim.robots'):
            _load(ep.name, ep.value, f'entry point {ep.value}', found)
    except Exception:   # noqa: BLE001: no metadata, no installed robots
        pass
    for folder in filter(None, os.environ.get('RATASIM_ROBOTS', '').split(':')):
        folder = os.path.abspath(os.path.expanduser(folder))
        parent, slug = os.path.split(folder.rstrip('/'))
        if parent not in sys.path:
            sys.path.append(parent)         # last: nothing else in it hides an installed module
        _load(slug, slug, folder, found)
    return dict(sorted(found.items(), key=lambda kv: (kv[1].order, kv[0])))


def robots():
    """Every robot: {slug: Robot}, in `ratasim help`'s order."""
    global _ROBOTS
    if _ROBOTS is None:
        _ROBOTS = _discover()
    return _ROBOTS


def _is_robot(folder):
    init = os.path.join(folder, '__init__.py')
    return os.path.isfile(init) and '\nROBOT = ' in '\n' + open(init, encoding='utf-8').read()


def adopt(args):
    """args with its robots' folders (~/src/mybot; the command itself, or in a list: zorobot,~/src/mybot) as their
    commands, each folder added to RATASIM_ROBOTS: for this process and the ones it starts."""
    out, before = [], ''
    for i, a in enumerate(args):
        pieces = a.split(',')
        for k, piece in enumerate(pieces):
            path = os.path.abspath(os.path.expanduser(piece))
            named = '/' in piece or piece == '.'
            if before == '--fw' or not (named or i == 0 and piece and not get(piece)) or not _is_robot(path):
                continue
            slug = os.path.basename(path)
            known = os.environ.get('RATASIM_ROBOTS', '').split(':')
            if path not in [os.path.abspath(os.path.expanduser(f)) for f in known if f]:
                os.environ['RATASIM_ROBOTS'] = ':'.join(filter(None, [path, *known]))
                global _ROBOTS
                _ROBOTS = None
            robot = get(slug)
            if not robot or os.path.dirname(os.path.abspath(sys.modules[robot.module].__file__)) != path:
                raise SystemExit(f'ratasim: the robot in {path} cannot be used: ' + (
                    f'{slug!r} is already another ({robot.module}); rename its folder' if robot else 'it did not load'))
            pieces[k] = slug
        out.append(','.join(pieces))
        before = a
    return out


def get(slug):
    """A robot by its slug (its command), or None."""
    return robots().get(slug)


def of(obj):
    """The robot whose package an object (a robot's instance or class) comes from, or None."""
    module = (obj if isinstance(obj, type) else type(obj)).__module__
    for r in robots().values():
        if module == r.module or module.startswith(r.module + '.'):
            return r
    return None
