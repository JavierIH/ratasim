"""--fw DIR (every robot): its firmware from another folder: a clone of its makers' repository with your changes, or, for
the starter, your own .c and .cpp files. Built for the simulated chip as theirs is.

    ratasim zorobot --fw ~/src/ZoroBot3 --maze apec2026 --run
    ZOROBOT3_DIR=~/src/ZoroBot3 ratasim zorobot --maze apec2026 --run       # the same
    ratasim matrix out --robots zorobot --fw makers,~/src/ZoroBot3          # theirs and yours, side by side

A robot says in its ROBOT's dirs (ratasim/registry.py) which environment variables put another folder in the place of
its submodules, its firmware's first: --fw sets that one, before the robot's modules read it. A submodule replaced so
is not asked for (ratasim/paths.py).
"""
import os
import subprocess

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


def use(robot, folder):
    """Its firmware from this folder, in this process and the ones it starts."""
    name = variable(robot)
    if name is None:
        raise SystemExit(f'ratasim {robot.slug}: it takes no --fw (docs/developers.md: Your own firmware)')
    path = os.path.abspath(os.path.expanduser(folder))
    if not os.path.isdir(path):
        raise SystemExit(f'ratasim {robot.slug}: --fw {folder}: no such folder')
    os.environ[name] = path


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
