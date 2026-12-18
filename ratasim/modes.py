"""The ways each robot can be launched: `ratasim ROBOT --help` prints them first, before its options. Each robot lists
its own (modes in its package's ROBOT, ratasim/registry.py): (command, what it runs), one line each, as its run.py
takes them.
"""
from . import registry


def text(robot):
    """The modes block of `robot`, or '' if it has none listed."""
    r = registry.get(robot)
    rows = r.modes if r else []
    if not rows:
        return ''
    width = max(len(c) for c, _ in rows) + 3
    lines = [f'{robot}: its modes (with --maze NAME, --headless, --record OUT.mp4 ... below)', '']
    lines += ['    ' + c.ljust(width) + what for c, what in rows]
    return '\n'.join(lines) + '\n'
