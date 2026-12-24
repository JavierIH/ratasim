"""--fw DIR (every robot): its firmware from another folder: a clone of its makers' repository with your changes, or,
for the starter, your own .c, .cpp or .ino files or your STM32Cube project, or one of its examples by its name (--fw
solver). Built for the simulated chip as theirs is.

    ratasim zorobot --fw ~/src/ZoroBot3 --maze apec2026 --run
    ZOROBOT3_DIR=~/src/ZoroBot3 ratasim zorobot --maze apec2026 --run       # the same
    ratasim matrix out --robots zorobot --fw makers,~/src/ZoroBot3          # theirs and yours, side by side

A robot says in its ROBOT's dirs (ratasim/registry.py) which environment variables put another folder in the place of
its submodules, its firmware's first: --fw sets that one, before the robot's modules read it. A submodule replaced so
is not asked for (ratasim/paths.py).
"""
import os
import subprocess
import sys

from . import paths

USED = None     # this run's folder, if not its makers' (its --json result)


def split(args):
    """args without its --fw option, and its folder (None: not given)."""
    rest, folder = [], None
    it = iter(args)
    for a in it:
        if a == '--fw':
            folder = next(it, None)
            if folder is None:
                raise SystemExit('ratasim: --fw needs a folder')
        elif a.startswith('--fw='):
            folder = a[len('--fw='):]
        else:
            rest.append(a)
    return rest, folder


def variable(robot):
    """The environment variable with its firmware's folder, or None: it takes no other."""
    return next(iter(robot.dirs), None)


def examples(robot):
    """{name: folder} of the firmware it comes with, for one that runs yours (the starter's: its fw/'s folders)."""
    if robot.dirs.get(variable(robot)) != '':
        return {}
    fw = os.path.join(os.path.dirname(sys.modules[robot.module].__file__), 'fw')
    return {f: os.path.join(fw, f) for f in sorted(os.listdir(fw))
            if any(os.path.isfile(os.path.join(fw, f, main)) for main in ('main.c', f + '.ino', 'Core/Src/main.c'))}


def find(robot, folder):
    """The folder that --fw names: a folder, or one of its examples."""
    if variable(robot) is None:
        raise SystemExit(f'ratasim {robot.slug}: it takes no --fw (docs/developers.md: Your own firmware)')
    path = os.path.abspath(os.path.expanduser(folder))
    if os.path.isdir(path):
        alike(robot, path)
        return path
    own = examples(robot)
    if folder not in own:
        raise SystemExit(f'ratasim {robot.slug}: --fw {folder}: no such folder'
                         + (f' (nor one of its examples: {", ".join(own)})' if own else ''))
    return own[folder]


def alike(robot, path):
    """Stops with a message if a folder shares none of its makers' repository's own folders (one inside it, say)."""
    def folders(d):
        return {f for f in os.listdir(d) if f[0] != '.' and os.path.isdir(os.path.join(d, f))}
    sub = robot.dirs[variable(robot)]
    theirs = folders(os.path.join(paths.REPO, sub)) if sub and not paths.empty(sub) else set()
    if theirs and not theirs & folders(path):
        above = os.path.dirname(path)
        raise SystemExit(f'ratasim {robot.slug}: --fw {path}: not laid out as its makers\' repository, with '
                         f'{", ".join(sorted(theirs))}' + (f': --fw {above}?' if theirs & folders(above) else ''))


def use(robot, folder):
    """Its firmware from this folder, in this process and the ones it starts."""
    path = find(robot, folder)
    os.environ[variable(robot)] = path


def replaced(robot):
    """{its submodule: the folder in its place}, by the variables that are set."""
    return {sub: os.environ[name] for name, sub in robot.dirs.items() if sub and os.environ.get(name)}


def folder(robot):
    """Its firmware's folder if it is not its makers' (--fw, or its variable), or None."""
    name = variable(robot)
    return os.environ.get(name) if name else None


def describe(path):
    """A folder and, if git has it, its commit: 'DIR (main 1a2b3c4, 2 files changed)'."""
    def git(*args):
        r = subprocess.run(['git', '-C', path, *args], capture_output=True, text=True, timeout=20)
        return r.stdout.strip() if r.returncode == 0 else ''
    try:
        commit = git('rev-parse', '--short', 'HEAD')
        if not commit:
            return path
        changed = len(git('status', '--porcelain', '--untracked-files=no', '--', '.').splitlines())
        branch = git('rev-parse', '--abbrev-ref', 'HEAD').replace('HEAD', '')        # none: at a commit
        return f'{path} ({f"{branch} {commit}".strip()}' + (
            f', {changed} file{"s" if changed > 1 else ""} changed)' if changed else ')')
    except (OSError, subprocess.TimeoutExpired):
        return path
