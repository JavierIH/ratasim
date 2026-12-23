"""ratasim new: a robot of your own in a folder of yours (your robot's repository, say): a working copy of one of
ratasim's, to change piece by piece into yours.

    ratasim new ~/src/mybot                         # from the starter: your firmware on a small HAL (hal.h)
    ratasim new ~/src/mybot --from ukmarsbot        # from the robot closest to yours, by its chip and SDK
    ratasim ~/src/mybot --maze stairs               # it runs, as the one it was copied from does

The folder's name is the robot's in ratasim (letters, digits and _). The copy imports ratasim's shared parts and is
not in its repository, so a later ratasim runs it too. What is in each file: docs/your-robot.md.
"""
import argparse
import importlib.util
import os
import re
import shutil
import sys

from . import paths, registry

LEFT_OUT = shutil.ignore_patterns('build', '__pycache__', '*.pyc', 'cad')       # made again when it runs
TEXT = ('.py', '.c', '.cpp', '.h', '.hpp', '.md', '.mk')


def _own(text, source, slug):
    """A file of robot source as robot slug's, outside ratasim: its imports of ratasim's parts by name, its commands,
    paths and (the starter's) variable its own."""
    text = re.sub(r'^(\s*)from \.\.(\w[\w.]*) import', r'\1from ratasim.\2 import', text, flags=re.M)
    text = re.sub(r'^(\s*)from \.\. import', r'\1from ratasim import', text, flags=re.M)
    text = re.sub(rf'\bratasim([ ./]){source}\b', lambda m: ('ratasim ' if m[1] == ' ' else '') + slug, text)
    return text.replace('STARTER_FW_DIR', f'{slug.upper()}_FW_DIR') if source == 'starter' else text


def _declared(text, old, name):
    """Its __init__.py with its own name and maker."""
    text = re.sub(r"\bname='[^']*', maker='[^']*'", lambda m: f"name={name!r}, maker='you'", text, count=1)
    text = re.sub(r"\babout='[^']*'", lambda m: f"about={name + ' in a maze'!r}", text, count=1)
    return re.sub(r'\border=\d+', 'order=1000', text, count=1)


def why_not(folder, slug):
    """Why it cannot be made there, or None."""
    from .cli import COMMANDS
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', slug):
        return f"{slug!r}: its folder's name is the robot's: letters, digits and _ (its first, a letter)"
    if registry.get(slug) or slug in COMMANDS or slug in ('help', 'new'):
        return f'{slug!r} is already a robot or a command of ratasim: another name'
    if importlib.util.find_spec(slug):
        return f'{slug!r} is already the name of a Python module: another name'
    if os.path.exists(folder) and (not os.path.isdir(folder) or os.listdir(folder)):
        return f'{folder} is already there, and not empty'
    if (folder + os.sep).startswith(paths.PACKAGE + os.sep):
        return f"{folder} is in ratasim's package: give a folder of your own"
    return None


def make(folder, source, name=None):
    """The copy of robot source in folder. Returns its command (its folder's name)."""
    slug = os.path.basename(folder)
    robot = registry.get(source)
    shutil.copytree(os.path.join(paths.PACKAGE, source), folder, ignore=LEFT_OUT, dirs_exist_ok=True)
    for where, _, files in os.walk(folder):
        for f in files:
            if not (f.endswith(TEXT) or f == 'Makefile'):
                continue
            path = os.path.join(where, f)
            with open(path, encoding='utf-8', newline='') as h:
                was = h.read()
            now = _own(was, source, slug)
            if path == os.path.join(folder, '__init__.py'):
                now = _declared(now, robot.name, name or slug)
            elif path == os.path.join(folder, 'run.py'):        # what its window and its video are called
                now = re.sub(r"\ba, '[^']*'(?=, (led|max_s)=)", lambda m: f'a, {name or slug!r}', now)
            if now != was:
                with open(path, 'w', encoding='utf-8', newline='') as h:
                    h.write(now)
    with open(os.path.join(folder, '.gitignore'), 'a') as f:
        f.write('build/\n__pycache__/\n')
    return slug


def main(argv=None):
    p = argparse.ArgumentParser(prog='ratasim new', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('folder', help="its folder, new or empty: its name is the robot's")
    p.add_argument('--from', dest='source', metavar='ROBOT', default='starter',
                   help="the robot it starts as (default: the starter; ratasim help lists them)")
    p.add_argument('--name', help="its name on screen (default: its folder's)")
    a = p.parse_args(argv)
    folder = os.path.abspath(os.path.expanduser(a.folder))
    robot = registry.get(a.source)
    if not robot or not robot.module.startswith('ratasim.'):
        ours = [s for s, r in registry.robots().items() if r.module.startswith('ratasim.')]
        p.error(f"--from {a.source}: not one of ratasim's robots ({' '.join(ours)})")
    problem = why_not(folder, os.path.basename(folder))
    if problem:
        p.error(problem)
    slug = make(folder, a.source, a.name)
    starter = a.source == 'starter'
    rows = [('config.py', 'its numbers: wheels, motors, mass, sensors, its start'),
            ('fw/example/' if starter else 'fw/',
             'its firmware, on fw/hal.h (or --fw solver, which solves the maze; or --fw DIR, yours)' if starter else
             "its chip, simulated, and its Makefile; its firmware is its makers', until --fw DIR gives yours"),
            ('model.py', 'its body in MuJoCo'), ('robot.py', 'what its sensors read, what its motors do')]
    print(f'{folder}: {slug}, a copy of {robot.name}. It runs as it is:\n\n    ratasim {a.folder} --maze stairs\n\n'
          'Yours to change (docs/your-robot.md):\n')
    for f, what in rows:
        print(f'    {f:<14}{what}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
