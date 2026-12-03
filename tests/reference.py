#!/usr/bin/env python3
"""Every robot's run, exactly: a reference to check a refactor against (it must change nothing).

    python tests/reference.py save [robot ...]     # run them, keep what identifies each run (REFERENCE)
    python tests/reference.py check [robot ...]    # run them again: identical to the kept ones, or where they differ
    python tests/reference.py twice [robot ...]    # run each twice now: is it deterministic?

Each robot runs in the OSHWDEM 2026 maze as tests/robots.py's short check starts it (its default seeds: its noise
the same each run), with no window, for SECONDS of simulated time, its joints and pose traced every 10 ms (--trace,
ratasim/trace.py). What identifies a run: its stopwatch's lines, its end line (its simulated time and pose), its wall
touches, its trace's samples, a SHA-256 of its pose (x, y, heading) for each simulated second (the first that differs
says when two runs part) and one of all its joints (a model whose joints are renamed or reordered, its robot moving
the same, differs only there). Bit for bit: the same machine, MuJoCo and compiler give the same; another machine may not, so the
reference is kept in ratasim/build/ (not committed) and made on the machine that checks against it.
"""
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REFERENCE = os.path.join(REPO, 'ratasim', 'build', 'reference.json')
MAZE = 'oshwdem2026'
# Each robot's command (as tests/robots.py's short check starts it) and its simulated seconds: its start and a few
# seconds of running (its search's first cells) or more.
ROBOTS = {
    'ratatron': (['ratatron', '--speed', '0', '--no-pty', '--erase-flash', '--flash', '{tmp}/flash.bin'], 30),
    'zorobot': (['zorobot'], 30),
    'gamusino': (['gamusino'], 20),
    'bulebule': (['bulebule', '--erase-flash', '--flash', '{tmp}/flash.bin'], 35),
    'nezumibot': (['nezumibot', '--hand', 'left'], 30),
    'perenquen': (['perenquen', '--side', 'right', '--gain', '30'], 25),
    'fujin': (['fujin'], 35),
    'futura': (['futura'], 20),
    'ukmarsbot': (['ukmarsbot'], 30),
    'miniskybot': (['miniskybot'], 25),
    'kerise': (['kerise'], 30),
    'koguma': (['koguma'], 30),
    'ocelli': (['ocelli'], 25),
    'mmkit': (['mmkit'], 30),
}


def run(robot):
    """One run of a robot: what identifies it (a dict)."""
    args, seconds = ROBOTS[robot]
    with tempfile.TemporaryDirectory() as tmp:
        trace = os.path.join(tmp, 'trace.npz')
        cmd = [a.replace('{tmp}', tmp) for a in args] + ['--headless', '--maze', MAZE, '--max-s', str(seconds),
                                                         '--trace', trace]
        out = subprocess.run([sys.executable, '-m', 'ratasim'] + cmd, cwd=REPO, stdin=subprocess.DEVNULL,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=1800).stdout
        got = {
            'command': 'ratasim ' + ' '.join(args + ['--maze', MAZE, '--max-s', str(seconds)]),
            'stopwatch': re.findall(r'stopwatch: .*', out),
            'end': re.sub(r' simulated in \d+ s', ' simulated',        # its wall clock's seconds left out
                          (re.findall(r'^(?:## )?end: .*', out, re.M) or [''])[-1]),
            'touches': re.findall(r'touches (\S+) at', out),
            'error': 'Traceback' if 'Traceback' in out else '',
        }
        if not os.path.exists(trace):
            got.update(samples=0, trace=[], error=got['error'] or 'no trace')
            return got
        tr = np.load(trace)
        t = tr['t']
        got['samples'] = int(len(t))
        got['trace'] = []           # its pose (x, y, heading) each second
        for second in range(int(t[-1] // 1000) + 1 if len(t) else 0):
            m = (t >= second * 1000) & (t < (second + 1) * 1000)
            h = hashlib.sha256(np.ascontiguousarray(t[m]).tobytes())
            h.update(np.ascontiguousarray(tr['pose'][m]).tobytes())
            got['trace'].append(h.hexdigest()[:16])
        h = hashlib.sha256(' '.join(map(str, tr['names'])).encode())      # its joints (its wheels ...), by name
        h.update(np.ascontiguousarray(tr['qpos']).tobytes())
        got['joints'] = h.hexdigest()[:16]
    return got


def differences(a, b):
    """How two runs of a robot differ (empty: identical)."""
    out = [f'{a.get("error") or b.get("error")} (no run to compare)'] if a.get('error') or b.get('error') else []
    for key in ('stopwatch', 'end', 'touches', 'samples'):
        if a.get(key) != b.get(key):
            out.append(f'{key}: {a.get(key)!r} / {b.get(key)!r}')
    ta, tb = a.get('trace', []), b.get('trace', [])
    first = next((i for i, (x, y) in enumerate(zip(ta, tb)) if x != y), None)
    if first is not None:
        out.append(f'trace: from second {first} of the simulation on')
    elif len(ta) != len(tb):
        out.append(f'trace: {len(ta)} / {len(tb)} seconds')
    elif not out and a.get('joints') != b.get('joints'):
        out.append('joints: its pose the same all along, its joints not (renamed, reordered or added?)')
    return out


def run_all(robots, workers):
    with ThreadPoolExecutor(workers) as ex:
        return dict(zip(robots, ex.map(run, robots)))


def main(args):
    if not args or args[0] not in ('save', 'check', 'twice'):
        print(__doc__)
        return 2
    mode, robots = args[0], args[1:] or list(ROBOTS)
    for r in robots:
        if r not in ROBOTS:
            sys.exit(f'unknown robot {r!r} (robots: {" ".join(ROBOTS)})')
    workers = max(1, min(len(robots), (os.cpu_count() or 2) - 2))
    if mode == 'save':
        got = run_all(robots, workers)
        kept = json.load(open(REFERENCE)) if os.path.exists(REFERENCE) else {}
        kept.update(got)
        os.makedirs(os.path.dirname(REFERENCE), exist_ok=True)
        with open(REFERENCE, 'w') as f:
            json.dump(kept, f, indent=1)
        for r in robots:
            g = got[r]
            print(f'{r:10} {g["samples"]:5d} samples, {g["end"]}' + (f'  ERROR {g["error"]}' if g['error'] else ''))
        print(f'reference: {REFERENCE}')
        return 1 if any(got[r]['error'] for r in robots) else 0
    if mode == 'check':
        if not os.path.exists(REFERENCE):
            sys.exit(f'no reference ({REFERENCE}): python tests/reference.py save first')
        kept = json.load(open(REFERENCE))
        missing = [r for r in robots if r not in kept]
        if missing:
            sys.exit(f'not in the reference: {" ".join(missing)} (python tests/reference.py save {" ".join(missing)})')
        got = run_all(robots, workers)
        pairs = {r: (kept[r], got[r]) for r in robots}
    else:
        first = run_all(robots, workers)
        second = run_all(robots, workers)
        pairs = {r: (first[r], second[r]) for r in robots}
    differ = []
    for r, (a, b) in pairs.items():
        d = differences(a, b)
        print(f'{r:10} ' + ('identical' if not d else 'DIFFERENT: ' + '; '.join(d)), flush=True)
        differ += [r] if d else []
    if differ:
        print('different: ' + ' '.join(differ))
    return 1 if differ else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
