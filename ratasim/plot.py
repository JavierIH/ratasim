"""A run drawn, as a page for your browser (one file, nothing else needed): its way over the maze coloured by its
speed, its touches, and under it its speed and any other of its signals. Two or three files are drawn together: a
change beside what it was before, or the simulated robot's log beside the real one's.

    ratasim starter --fw solver --headless --trace run.npz
    ratasim plot run.npz                                # run.html
    ratasim plot before.npz after.npz -o change.html    # both, on the same axes
    ratasim plot run.npz run.npz                        # two runs of one: its search and its race
    ratasim plot sim.txt real.txt                       # a robot's own logs

A file: a --trace, or a log, any text with a table in it: a line of names, then its rows of numbers (commas,
semicolons, tabs or spaces). Its time is its column t_ms, t_us, t_s (or time_ms ...), time or t (one of the last two:
seconds if its steps are under 0.05, else milliseconds). Files are set beside each other by their columns' names. For a
log against a trace, say which column is which, and what turns its unit into the trace's (its time too):

    ratasim plot run.npz real.csv --as speed_mm_s=Vel*1000 --as ir_mm.FL=front_left --as t_ms=stamp*0.1

In the page: point at a chart or at the map to read it, drag over a chart to look closer (the map follows), twice on it
for all of it again.
"""
import argparse
import base64
import json
import math
import os
import re
import sys
import webbrowser
import zipfile

import numpy as np

from .maze import Maze
from .trace import Trace

MOST = 3                # files: more colours than these are not told apart
STILL_MM_S = 5.0        # slower: standing
AFTER_MS = 500          # of a run after it is at the goal


def number(text):
    try:
        return float(text)
    except ValueError:
        return None


def split(line):
    line = line.strip()
    for by in ';,\t':
        if by in line:
            return [w.strip().strip('"') for w in line.rstrip(by).split(by)]
    return line.split()


def read_table(path):
    """The longest table in a text file: its columns' names and its rows."""
    best, names, rows = ([], []), None, []
    with open(path, encoding='utf-8', errors='replace') as f:
        lines = f.read().splitlines()
    for line in lines + ['']:
        words = split(line)
        values = [number(w) for w in words]
        if names and len(words) == len(names) and values[0] is not None:
            rows.append([math.nan if v is None else v for v in values])
            continue
        if len(rows) > len(best[1]):
            best = names, rows
        names = words if len(words) > 1 and all(w and v is None for w, v in zip(words, values)) else None
        rows = []
    if len(best[1]) < 2:
        raise SystemExit(f'ratasim: {path}: no table in it (a line of names, then rows of numbers)')
    return best[0], np.array(best[1])


def times(path, cols, rows):
    """Its time in ms, and the column it is in."""
    lower = [c.lower() for c in cols]
    for name, k in (('t_ms', 1.0), ('time_ms', 1.0), ('t_us', 0.001), ('time_us', 0.001), ('t_s', 1000.0),
                    ('time_s', 1000.0), ('time', None), ('t', None)):
        if name in lower:
            i = lower.index(name)
            t = rows[:, i]
            if k is None:
                k = 1000.0 if np.median(np.diff(t)) < 0.05 else 1.0
                print(f'{path}: its {cols[i]} taken as {"seconds" if k > 1 else "milliseconds"}')
            return t * k, i
    raise SystemExit(f'ratasim: {path}: no time in it (a column t_ms, t_us, t_s, time or t, or --as t_ms=COLUMN*K: it '
                     f'has {", ".join(cols)})')


def renamed(cols, rows, equals):
    """A log's columns by their names in the trace (--as NAME=COLUMN[*K])."""
    cols, rows = list(cols), rows.copy()
    for e in equals:
        m = re.fullmatch(r'([^=]+)=(.+?)(?:\*(-?[\d.eE+-]+))?', e)
        if not m:
            raise SystemExit(f'ratasim: --as {e}: NAME=COLUMN or NAME=COLUMN*NUMBER')
        if m[2] in cols:
            i = cols.index(m[2])
            cols[i] = m[1]
            rows[:, i] *= float(m[3] or 1)
    return cols, rows


def read_log(path, equals=()):
    """A robot's own log: its time (ms), its other columns' names, renamed by equals, and their rows."""
    if not os.path.isfile(path):
        raise SystemExit(f'ratasim: {path}: no such file')
    cols, rows = renamed(*read_table(path), equals)
    t, i = times(path, cols, rows)
    return t, cols[:i] + cols[i + 1:], np.delete(rows, i, axis=1)


def derived(t, cols, rows):
    """Its speed ahead and how far it has gone, from where it is, if it is known and they are not."""
    if 'x_mm' not in cols or 'y_mm' not in cols:
        return cols, rows
    x, y = rows[:, cols.index('x_mm')], rows[:, cols.index('y_mm')]
    more = {'distance_mm': np.concatenate([[0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])}
    s = np.maximum(np.gradient(t), 1e-6) / 1000
    vx, vy = np.gradient(x) / s, np.gradient(y) / s
    if 'heading_deg' in cols:
        h = np.radians(rows[:, cols.index('heading_deg')])
        more['speed_mm_s'] = -vx * np.sin(h) + vy * np.cos(h)
    else:
        more['speed_mm_s'] = np.hypot(vx, vy)
    more = {k: v for k, v in more.items() if k not in cols}
    return cols + list(more), np.column_stack([rows, *more.values()])


def stretches(t, speed, runs, touches):
    """What of it to look at: [name, from, to (ms), is it a run at the goal]: each run, from when it set off, the way
    back after it, and all."""
    def touched(a, b):
        n = sum(a <= at[0] < b for at in touches)
        return f', {n} touch{"es" if n > 1 else ""}' if n else ''
    out = []
    starts = [s for s, _ in runs] + [t[-1]]
    for i, (start, goal) in enumerate(runs):
        before = np.nonzero((t < start) & (np.abs(speed) < STILL_MM_S))[0]
        set_off = t[before[-1]] if len(before) else t[0]
        end = goal if goal >= 0 else starts[i + 1]
        took = f'{(goal - start) / 1000:.3f} s to the goal' if goal >= 0 else 'not at the goal'
        out.append([f'run {i + 1}: {took}{touched(set_off, end)}', set_off, min(end + AFTER_MS, t[-1]), goal >= 0])
        if goal >= 0 and starts[i + 1] - goal > 3000:
            out.append([f'after run {i + 1}{touched(goal, starts[i + 1])}', goal, starts[i + 1], False])
    return out + [['all of it', t[0], t[-1], False]]


def load(path, equals=()):
    """A file as the page takes it."""
    maze, runs, touches = None, [], []
    if os.path.isfile(path) and zipfile.is_zipfile(path):
        trace = Trace(path)
        maze, runs, touches = trace.maze, trace.runs, trace.touches
        cols, rows = trace.table()
        t, cols, rows = rows[:, 0], cols[1:], rows[:, 1:]
    else:
        t, cols, rows = read_log(path, equals)
    if len(t) < 2:
        raise SystemExit(f'ratasim plot: {path}: nothing in it')
    back = np.nonzero(np.diff(t) < 0)[0]        # switched on again: from there
    if len(back):
        t, rows = t[back[-1] + 1:], rows[back[-1] + 1:]
    cols, rows = derived(t, cols, rows)
    speed = rows[:, cols.index('speed_mm_s')] if 'speed_mm_s' in cols else np.zeros(len(t))
    return dict(name=os.path.basename(path), t=t, cols=cols, rows=rows, maze=maze, touches=touches,
                stretches=stretches(t, speed, runs, touches))


def packed(values):
    return base64.b64encode(np.asarray(values, '<f4').tobytes()).decode()


def page(files, title):
    """The page, as text."""
    maze = next((Maze.parse(f['maze']) for f in files if f['maze']), None)
    data = dict(title=title, files=[dict(name=f['name'], t=packed(f['t']), stretches=f['stretches'], touches=f['touches'],
                                         cols={c: packed(f['rows'][:, i]) for i, c in enumerate(f['cols'])})
                                    for f in files],
                maze=maze and dict(size=maze.size, walls=list(maze.segments()), goal=maze.goal()))
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'plot.html'), encoding='utf-8') as f:
        return f.read().replace('"DATA"', json.dumps(data, default=float).replace('</', '<\\/'))


def main(argv=None):
    p = argparse.ArgumentParser(prog='ratasim plot', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('files', nargs='+', metavar='FILE', help=f'a --trace NPZ or a log with a table, up to {MOST}')
    p.add_argument('-o', '--out', metavar='HTML', help="the page (default: the first file's name, .html)")
    p.add_argument('--as', dest='equals', action='append', default=[], metavar='NAME=COLUMN[*K]',
                   help="a log's column by its name in the other file, times K (repeatable)")
    p.add_argument('--open', action='store_true', help='open it in the browser')
    a = p.parse_args(argv)
    if len(a.files) > MOST:
        p.error(f'up to {MOST} files')
    files = [load(f, a.equals) for f in a.files]
    for e in a.equals:
        if e.split('=')[0] not in ('t_ms', 't_us', 't_s') and not any(e.split('=')[0] in f['cols'] for f in files):
            p.error(f'--as {e}: no log has that column')
    if len(files) > 1 and not set.intersection(*(set(f['cols']) for f in files)):
        print('they have no column of the same name: --as NAME=COLUMN says which is which')
    out = a.out or os.path.splitext(a.files[0])[0] + '.html'
    with open(out, 'w', encoding='utf-8') as f:
        f.write(page(files, ' · '.join(dict.fromkeys(f['name'] for f in files))))
    print(f'{out}: {os.path.getsize(out) / 1e6:.1f} MB, for your browser')
    if a.open:
        webbrowser.open('file://' + os.path.abspath(out))
    return 0


if __name__ == '__main__':
    sys.exit(main())
