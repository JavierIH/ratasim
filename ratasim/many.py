"""Many runs at once, each `ratasim ROBOT ... --headless` in its own process: what ratasim matrix and ratasim sweep
share. Each run leaves in its folder TAG.log (its command, what it printed) and TAG.json (its --json result)."""
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

from . import paths, registry


def command(*args):
    """`ratasim ARGS` as a command and its environment, to run from any folder, the user's (its paths are theirs):
    this ratasim, installed or not, and no module of that folder's taken for one of Python's."""
    env = dict(os.environ, MUJOCO_GL='egl')
    env['PYTHONPATH'] = os.pathsep.join(filter(None, [paths.REPO, env.get('PYTHONPATH')]))
    safe = ['-P'] if sys.version_info >= (3, 11) else []        # the current folder not on its path
    return [sys.executable, *safe, '-m', 'ratasim', *map(str, args)], env


def has_seed(robot):
    """Whether it takes --seed: its sensors have noise."""
    cmd, env = command(robot, '--help')
    return '--seed' in subprocess.run(cmd, capture_output=True, text=True, env=env).stdout


def run(out, tag, robot, args, max_s, after=None):
    """One run of a robot, its log and its result in out; after: the run (its tag) whose flash it goes on from.
    Returns the wall seconds it took."""
    base = os.path.join(out, tag)
    for old in ('.json', '.bin'):           # an earlier run's: not this one's, should it end with none
        if os.path.exists(base + old):
            os.unlink(base + old)
    args = [robot, '--headless', '--max-s', max_s, '--json', base + '.json', *args]
    if registry.get(robot).flash:
        args += ['--flash', base + '.bin']
        if after and os.path.exists(os.path.join(out, after + '.bin')):
            shutil.copy(os.path.join(out, after + '.bin'), base + '.bin')
    cmd, env = command(*args)
    t0 = time.monotonic()
    with open(base + '.log', 'w') as f:
        f.write('$ ratasim ' + ' '.join(map(str, args)) + '\n')
        f.flush()
        try:
            subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env,
                           timeout=max_s * 5 + 300)
        except subprocess.TimeoutExpired:
            f.write('\n## TIMEOUT\n')
    return round(time.monotonic() - t0)


def result(out, tag):
    """A run's --json result, or None (still running, or it broke: its log says)."""
    try:
        with open(os.path.join(out, tag + '.json')) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def error(out, tag):
    """What broke a run, from its log: '' if it does not say."""
    try:
        with open(os.path.join(out, tag + '.log'), errors='replace') as f:
            text = f.read()
    except OSError:
        return 'no log'
    if '## TIMEOUT' in text:
        return 'timeout'
    lines = [line for line in text.strip().splitlines()[1:] if line.strip()]
    if 'Traceback' in text or any(line.startswith('ratasim') for line in lines[-1:]):
        return lines[-1].strip()[:120]
    return ''


def each(f, jobs, workers, after=lambda job: None):
    """[f(job)] of every job, workers at a time; f returns (its row, a line about it), printed as each ends with how
    many are done. after(job): the job, before it in the list, whose end it waits for, or None."""
    done, rows = [0], {}

    def one(job):
        if after(job) is not None:
            rows[after(job)].result()
        row, line = f(job)
        done[0] += 1
        print(f'{done[0]:{len(str(len(jobs)))}}/{len(jobs)} {line}', flush=True)
        return row
    with ThreadPoolExecutor(workers) as ex:
        for job in jobs:
            rows[job] = ex.submit(one, job)
        return [rows[job].result() for job in jobs]
