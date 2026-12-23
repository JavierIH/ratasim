"""Where things are: the package runs from this repository (an editable install, `pip install -e .`)."""
import os

PACKAGE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(PACKAGE)
EXTERNAL = os.path.join(REPO, 'external')              # the robots' repositories (submodules)
RATATRON = os.path.join(EXTERNAL, 'ratatron')          # its firmware, its CAD, its tools (ratatron monitor)
ZOROBOT3 = os.path.join(EXTERNAL, 'ZoroBot3')          # its firmware
MAZEFILES = os.path.join(EXTERNAL, 'mazefiles')       # Peter Harrison's competition mazes (text, built at run time)
CLASSIC_MAZES = os.path.join(MAZEFILES, 'classic')    # the only ones ratasim loads (16x16, 180 mm cells)
SIM = PACKAGE
SIM_BUILD = os.path.join(SIM, 'build')                 # flash images, the simulator's serial port (not committed)
RUNTIME = os.path.join(os.environ.get('XDG_RUNTIME_DIR') or '/tmp', 'ratatron')   # shared with `ratatron connect --sim`
SIM_TTY = os.path.join(RUNTIME, 'sim-tty')             # the simulator's serial port (a link to its pseudo-terminal)


# What each command that is not a robot needs from the submodules (paths from the repository; one inside a
# submodule is initialised from its parent); a robot's are its ROBOT's needs (ratasim/registry.py). Commands not
# listed need none. Never `--recursive`: perenquen's repository has a broken gitlink.
_RATATRON = ['external/ratatron']
_ALL = ['external/ratatron', 'external/ZoroBot3', 'external/gamusino', 'external/NezumiBot', 'external/bulebule',
        'external/bulebule/src/mmlib', 'external/bulebule/src/printf', 'external/perenquen',
        'external/aversive4dspic', 'external/fujin', 'external/mazerunner-core', 'external/ukmarsbot',
        'external/Miniskybot', 'external/kerise-v1', 'external/KOGUMA.MkIIl', 'external/ocelli',
        'external/ported-micromouse']
NEEDS = {
    'batch': _RATATRON, 'curves': _RATATRON, 'failures': _RATATRON, 'mapdiff': _RATATRON,
    'demo': _RATATRON, 'ir-info': _RATATRON, 'real-ir': _RATATRON,
    'crash': _RATATRON + ['external/ZoroBot3'], 'loop': _RATATRON + ['external/ZoroBot3'],
    'mazefiles': ['external/mazefiles'],        # no command: a maze of its own (ratasim/maze.py)
    'drag-race': _ALL, 'maze-race': _ALL, 'minisumo': _ALL, 'portraits': _ALL,
}


def needs(command):
    """The submodules a command needs: a robot's (its ROBOT's needs) or another command's (NEEDS)."""
    from . import registry
    robot = registry.get(command)
    return list(robot.needs) if robot else NEEDS.get(command, [])


def empty(path):
    full = os.path.join(REPO, path)
    return not os.path.isdir(full) or not os.listdir(full)


def _inner(path):
    """(the repository it is a submodule of, its path there): ('.', external/bulebule), and (external/bulebule,
    src/mmlib) for one of a submodule's own."""
    top = '/'.join(path.split('/')[:2])
    return (top, path[len(top) + 1:]) if path != top else ('.', path)


def download(empties):
    """The git commands that download these submodules, one per repository they are submodules of (from this one's
    folder), its own first: all of its own, if they are many."""
    of = {}
    for path in sorted(empties, key=lambda p: p.count('/')):
        base, rel = _inner(path)
        of.setdefault(base, []).append(rel)
    if len(of.get('.', [])) > 5:
        of['.'] = []                # all of them
    return [' '.join(['git', *([] if base == '.' else ['-C', base]), 'submodule', 'update', '--init', *rels])
            for base, rels in of.items()]


def missing(command, fw=None):
    """What `command` needs and is not here: (its submodules that are empty, a message about a folder of --fw (fw, or
    as set) that lacks its own submodules or None)."""
    from . import firmware, registry
    robot = registry.get(command)
    instead = firmware.replaced(robot) if robot else {}         # another folder in a submodule's place: --fw
    if fw:
        instead[robot.dirs[firmware.variable(robot)]] = fw
    out, theirs = [], {}
    for path in needs(command):
        base, rel = _inner(path)
        if base in instead:                     # its makers' own submodules, in that folder
            if empty(os.path.join(instead[base], rel)):
                theirs.setdefault(instead[base], []).append(rel)
        elif path not in instead and empty(path):
            out.append(path)
    for folder, rels in theirs.items():
        rels = ' '.join(rels)
        return out, f'{folder} lacks its own submodules: git -C {folder} submodule update --init {rels}'
    return out, None


def require(command, ask=True, fw=None):
    """Makes sure the submodules `command` needs are there. If one is empty, asks (y/N) to download it with
    `git submodule update --init <it>`; without a terminal (or not ask), or on no, returns the message to exit with.
    None if all is well (or after downloading). fw: its firmware's folder, if not as set."""
    import subprocess
    import sys
    paths, theirs = missing(command, fw)
    for path in paths:
        base, rel = _inner(path)
        message = f'{path} is empty. Download it with: ' + ' && '.join(download(paths[paths.index(path):]))
        if not (ask and sys.stdin.isatty() and sys.stdout.isatty()):
            return message
        try:
            answer = input('%s is empty. Download it now? [y/N] ' % path).strip().lower()
        except EOFError:
            answer = ''
        if answer not in ('y', 'yes'):
            return message
        try:
            ok = subprocess.run(['git', '-C', os.path.join(REPO, base), 'submodule', 'update', '--init', rel])
        except OSError as e:
            return f'could not run git ({e}). {message}'
        if ok.returncode or empty(path):
            return f'git could not download it. {message}'
    return theirs
