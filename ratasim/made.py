"""Files made once and kept: a robot's meshes, its textures, its downloads, its firmware's library (in its build/).

Runs started together (ratasim matrix, ratasim sweep, tests) find them missing at the same time: alone() has one of
them make them while the others wait for it, and find them made. whole() puts a file in its place once it is all
written: a run stopped half way (Ctrl-C, a download cut) leaves none cut short, to be taken for a good one after.
"""
import fcntl
import os
from contextlib import contextmanager

_HELD = {}      # lock file: how many times this process holds it (a maker may call another of its folder's)


@contextmanager
def alone(folder, name='.lock'):
    """One process at a time in here for that folder (a lock file in it, freed if its process dies). A context, or a
    decorator: @alone(BUILD) on the function that looks whether its files are there and makes them."""
    path = os.path.join(os.path.abspath(folder), name)
    if _HELD.get(path):
        _HELD[path] += 1
        try:
            yield
        finally:
            _HELD[path] -= 1
        return
    os.makedirs(folder, exist_ok=True)
    with open(path, 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        _HELD[path] = 1
        try:
            yield
        finally:
            _HELD[path] = 0


@contextmanager
def whole(path, mode='wb'):
    """The file at path, written whole: a file beside it to write to, put in its place at the end of the block (and
    deleted, path left as it was, if the block raises)."""
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    part = f'{path}.{os.getpid()}.part'
    try:
        with open(part, mode) as f:
            yield f
        os.replace(part, path)
    finally:
        if os.path.exists(part):
            os.unlink(part)


def fresh(made, sources):
    """Are the files made there, none older than what it comes from (a missing source does not count)?"""
    return all(map(os.path.exists, made)) and \
        min(map(os.path.getmtime, made)) >= max(map(os.path.getmtime, filter(os.path.exists, sources)))


def fetch(url, path, timeout=60):
    """The file at url to path, whole."""
    import urllib.request
    request = urllib.request.Request(url, headers={'User-Agent': 'ratasim'})      # some sites refuse Python's
    with urllib.request.urlopen(request, timeout=timeout) as r, whole(path) as f:
        f.write(r.read())
