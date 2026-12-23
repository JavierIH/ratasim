#!/usr/bin/env python3
"""The failed runs of a batch (ratasim batch OUT_DIR), one line each: phase, race, how far along its route, why.

    ratasim failures OUT_DIR
"""
import argparse
import glob
import os
import re
from collections import Counter


def failures(log):
    """A log's failed runs: (its name, race, phase, how it ended, how far along its route, where, its speed)."""
    name, race, last, rows = os.path.basename(log)[:-4], 'search', None, []
    with open(log, errors='replace') as f:
        lines = f.read().splitlines()
    for line in lines:
        m = re.search(r'START mode (\S+)', line)
        if m:
            race = m.group(1)
        m = re.search(r'route (\d+) cells, (\d+) curves: end=(\w+) dist=([\d.]+)/([\d.]+)mm v=(\d+)/(\d+)', line)
        if m and m.group(3) not in ('ENC', 'IR'):
            last = m
        m = re.search(r'!! (FAST|RETURN|GOAL|OPTIM|SEARCH)?:? ?(\w+) at \((\d+),(\d+)\)(\w)', line)
        if m and 'Position lost' in line:
            end, along, speed = '?', 'nan', ''
            if last:
                end, along = last.group(3), f'{float(last.group(4)) / float(last.group(5)):.2f}'
                speed = f'{last.group(6)}/{last.group(7)}'
            rows.append((name, race, m.group(1) or '?', end, along, f'({m.group(3)},{m.group(4)}){m.group(5)}', speed))
            last = None
        if 'target unreachable at' in line:
            rows.append((name, race, 'SEARCH', 'UNREACHABLE', '', '', ''))
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out_dir')
    rows = [r for log in sorted(glob.glob(os.path.join(p.parse_args().out_dir, '*.log'))) for r in failures(log)]
    for r in rows:
        print('  '.join(f'{c:<26}' if i == 0 else f'{c:<8}' for i, c in enumerate(r)))
    print(Counter((r[1], r[2]) for r in rows))


if __name__ == '__main__':
    main()
