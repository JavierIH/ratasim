#!/usr/bin/env python3
"""Each turn of a run, from its --trace NPZ: how far off the ideal line its robot leaves it (a cell's centre line, or a
diagonal through the walls' middles), outward of the turn or inward. Its makers tuned their turn tables on the real
robot until its turns ended centred: a simulated robot that leaves them off is off the real one.

    ratasim turns TRACE.npz [TRACE.npz ...] [--from S] [--to S] [--log] [--list]

--log: each trace's window from the log beside it (TRACE.log, its runner's output): from its stopwatch's run 1 start
to its goal or its first touch after it. --list: every turn, not only the summary.

A stretch: the heading within 3 deg of a multiple of 45 for 20 mm or more; a turn: from one stretch to the next with
another heading. Its exit: the next stretch's offset 15 mm into it, + outward (a left turn's right).
"""
import argparse
import math
import os
import re

import numpy as np

CELL = 180.0


def offset(x, y, heading):
    """Signed offset (mm, + to the robot's left) from the ideal line of a heading (deg, 0 north, + to the left; a
    multiple of 45): the centre line of its column or row, or the diagonal through the walls' middles."""
    k = int(round(heading / 45.0)) % 8
    if k % 2 == 0:
        if k in (0, 4):                         # north, south
            o = (x % CELL) - CELL / 2
            return -o if k == 0 else o
        o = (y % CELL) - CELL / 2               # west (its left the south), east
        return -o if k == 2 else o
    s = x + y if k in (1, 5) else x - y         # north-west and south-east keep x + y, the others x - y
    d = ((s % CELL) - CELL / 2) / math.sqrt(2)
    hx, hy = -math.sin(math.radians(heading)), math.cos(math.radians(heading))
    nx, ny = (1, 1) if k in (1, 5) else (1, -1)
    return d * (nx * -hy + ny * hx) / math.sqrt(2)


def stretches(t, pose, tol=3.0, min_mm=20.0):
    """(first, last index, heading, length mm) of each stretch."""
    hd = np.degrees(np.unwrap(np.radians(pose[:, 2])))
    near = np.abs(((hd + 22.5) % 45) - 22.5) < tol
    out, i, n = [], 0, len(t)
    while i < n:
        if not near[i]:
            i += 1
            continue
        j, target = i, round(hd[i] / 45) * 45
        while j + 1 < n and near[j + 1] and round(hd[j + 1] / 45) * 45 == target:
            j += 1
        length = float(np.sum(np.hypot(np.diff(pose[i:j + 1, 0]), np.diff(pose[i:j + 1, 1]))))
        if length >= min_mm:
            out.append((i, j, target, length))
        i = j + 1
    return out


def turns(path, t0=None, t1=None, into_mm=15.0):
    """Each turn of a trace between t0 and t1 (s): (time s, turn deg + left, exit offset mm + outward, speed m/s
    before it, cell)."""
    tr = np.load(path)
    t, pose = tr['t'] / 1000.0, tr['pose'].astype(float)
    m = (t >= (t[0] if t0 is None else t0)) & (t <= (t[-1] if t1 is None else t1))
    t, pose = t[m], pose[m]
    st = stretches(t, pose)
    out = []
    for a, b in zip(st, st[1:]):
        dh = (b[2] - a[2] + 180) % 360 - 180
        if dh == 0:
            continue
        i, j = b[0], b[1]
        d = np.concatenate([[0], np.cumsum(np.hypot(np.diff(pose[i:j + 1, 0]), np.diff(pose[i:j + 1, 1])))])
        k = min(i + int(np.searchsorted(d, into_mm)), j)
        k0 = max(a[0], a[1] - 5)
        v = float(np.hypot(*(pose[a[1], :2] - pose[k0, :2]))) / max(1e-6, t[a[1]] - t[k0]) / 1000.0
        out.append((float(t[i]), int(dh), -np.sign(dh) * offset(pose[k, 0], pose[k, 1], b[2]), v,
                    (int(pose[i, 0] // CELL), int(pose[i, 1] // CELL))))
    return out


def window(log):
    """A run's window in its runner's log: its stopwatch's run 1 start (less 1 s) to its goal or first touch."""
    text = open(log, errors='replace').read()
    s = re.search(r'\[\s*([\d.]+)\] stopwatch: run 1 started', text)
    if not s:
        return None, None
    t0 = float(s[1]) - 1.0
    ends = [float(e) for e in re.findall(r'\[\s*([\d.]+)\] (?:touches|stopwatch: run 1 at the goal)', text)]
    ends = [e for e in ends if e > t0 + 1.0]
    return t0, (min(ends) if ends else None)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('traces', nargs='+')
    p.add_argument('--from', dest='t0', type=float)
    p.add_argument('--to', dest='t1', type=float)
    p.add_argument('--log', action='store_true', help="each trace's window from the log beside it")
    p.add_argument('--list', action='store_true', help='every turn')
    a = p.parse_args()
    rows = []
    for path in a.traces:
        t0, t1 = a.t0, a.t1
        if a.log:
            t0, t1 = window(os.path.splitext(path)[0] + '.log')
            if t0 is None:
                print(f'{path}: no run in its log')
                continue
        for r in turns(path, t0, t1):
            rows.append((os.path.basename(path),) + r)
            if a.list:
                print(f'{os.path.basename(path):40} {r[0]:7.2f} s {r[1]:+4d} deg at {r[4]}, {r[3]:4.2f} m/s: '
                      f'{r[2]:+6.1f} mm outward')
    if not rows:
        return
    allo = np.array([r[3] for r in rows])
    print(f'{len(rows)} turns: their exits {allo.mean():+.1f} mm outward on average, {np.sqrt((allo ** 2).mean()):.1f} rms')
    for dh in sorted({r[2] for r in rows}):
        o = np.array([r[3] for r in rows if r[2] == dh])
        print(f'  {dh:+4d} deg (+ left): {len(o):3d}, mean {o.mean():+6.1f}, median {np.median(o):+6.1f}, '
              f'p25 {np.percentile(o, 25):+6.1f}, p75 {np.percentile(o, 75):+6.1f} mm')


if __name__ == '__main__':
    main()
