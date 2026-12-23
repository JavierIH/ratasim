"""A robot's firmware as a library: made when a source changed, and loaded anew for each boot.

Each robot's firmware (its makers' code on its simulated chip, ratasim/ROBOT/fw) is built by its fw/Makefile into a
shared library that its robot loads through ctypes. On the chip a boot starts its static variables from zero; a
library loaded twice from one path is loaded once, its variables as the last boot left them. So each boot
(FirmwareLib) loads its own copy of the library, and deletes it when closed. A robot's firmware class inherits from
FirmwareLib and declares its chip's functions (their argtypes and restype) on .lib.
"""
import atexit
import ctypes as C
import glob
import hashlib
import os
import re
import shutil
import signal
import subprocess
import tempfile

from . import paths
from .made import alone


PACKAGE = os.path.dirname(os.path.abspath(__file__))


def _inside(path, folder):
    return os.path.abspath(path).startswith(os.path.join(folder, ''))


_COPIES = []


def _copy(lib):
    """A copy of a library, deleted when the process ends (or by close(), a boot's)."""
    name, _ = os.path.splitext(os.path.basename(lib))
    fd, path = tempfile.mkstemp(prefix=name.split('__')[0] + '__', suffix='.so')
    os.close(fd)
    shutil.copyfile(lib, path)
    if not _COPIES:
        atexit.register(lambda: [os.path.exists(p) and os.unlink(p) for p in _COPIES])
    _COPIES.append(path)
    return path


def _forget(build):
    """The forks' build folders in it whose sources' folders are no longer there: deleted."""
    with alone(build, '.forks.lock'):
        for stamp in glob.glob(os.path.join(build, 'fw-*', '.*.dirs')):
            with open(stamp) as f:
                folders = [v.split('=', 1)[1] for v in f.read().split('\n') if '=' in v]
            if not all(map(os.path.exists, folders)):
                shutil.rmtree(os.path.dirname(stamp), ignore_errors=True)


def make(fw_dir, lib, *variables, jobs=None):
    """Its library made (make -s -C fw_dir, only what a changed source needs), with make's variables ('NAME=value')
    and RATASIM, this package's folder (its shared parts, as ratasim/opencm3/, for a robot outside it);
    returns this process's copy of it. One make at a time per build folder (a lock file in lib's): runs started
    together (ratasim matrix) would otherwise each relink it, and one copy it while another's linker is writing it;
    and one with another firmware (a fork's, --fw) may make it again before this one's first boot."""
    build = os.path.dirname(lib) or '.'
    # Its sources' folders: its variables NAME_DIR=... and SKETCH=...
    dirs = '\n'.join(v for v in variables if v.split('=', 1)[0].endswith('_DIR') or v.startswith('SKETCH='))
    # A fork's (a folder outside this repository: --fw) has a build folder of its own, so that it and its makers' are
    # each built once however many times one is run after the other (their Makefiles build in BUILD).
    outside = [v for v in dirs.split('\n') if v and not _inside(v.split('=', 1)[1], paths.REPO)]
    if outside and _inside(fw_dir, PACKAGE):
        _forget(build)
        build = os.path.join(build, 'fw-' + hashlib.sha256(dirs.encode()).hexdigest()[:10])
        lib = os.path.join(build, os.path.basename(lib))
        variables += (f'BUILD={build}',)
        os.makedirs(build, exist_ok=True)
    # When its folders or its Makefile are not the last build's here, all of it is made again (make -B); make alone would
    # keep objects newer than the other sources, or made with other flags.
    stamp = os.path.join(build, '.' + os.path.basename(lib) + '.dirs')
    with open(os.path.join(fw_dir, 'Makefile'), 'rb') as f:
        makefile = 'Makefile ' + hashlib.sha256(f.read()).hexdigest()[:16]
    with alone(build, '.make.lock'):
        try:
            with open(stamp) as f:
                *was, last = f.read().split('\n')
            if not last.startswith('Makefile '):        # a stamp from before it had the Makefile's
                was, last = was + [last], ''
            again = 'its sources from ' + ', '.join(dirs.split('\n')) if '\n'.join(was) != dirs else \
                'its Makefile changed' if last != makefile else ''
        except OSError:
            again = ''      # its first build here, or one from before this stamp
        if again:
            print(f'{os.path.basename(lib)}: {again}: made again')
        try:
            subprocess.run(['make', '-s'] + (['-B'] if again else []) + ([f'-j{jobs}'] if jobs else [])
                           + ['-C', fw_dir, f'RATASIM={PACKAGE}'] + list(variables), check=True)
        except FileNotFoundError:
            raise SystemExit("ratasim: 'make' was not found: install make and a C compiler (see README, Getting started)")
        except subprocess.CalledProcessError as e:
            raise SystemExit(f'ratasim: its firmware did not build (make -C {fw_dir}: exit {e.returncode}); '
                             "make's errors are above")
        with open(stamp, 'w') as f:
            f.write(dirs + '\n' + makefile)
        return _copy(lib)


SIGNALS = {signal.SIGSEGV: 'a bad pointer', signal.SIGBUS: 'a bad address', signal.SIGABRT: 'an abort()',
           signal.SIGFPE: 'a division by zero (most chips give 0 or -1 and go on)', signal.SIGILL: 'an illegal instruction'}


def trace(lib, pcs, most=6):
    """Where these addresses are in a loaded library's code, by its debug information (binutils' addr2line): its own
    functions, their files and lines, the simulated chip's around them left out."""
    base = None
    with open('/proc/self/maps') as f:
        for line in f:
            if line.rstrip('\n').endswith(lib):
                base = int(line.split('-')[0], 16)
                break
    if base is None:
        return []
    size = os.path.getsize(lib) + (1 << 24)     # and its zeroed variables after it
    # An address in a trace is where its call returns: the call is just before it.
    own = [hex(pc - base - 1) for pc in pcs if base <= pc < base + size]
    if not own:         # (addr2line with none would read them from the terminal)
        return []
    try:
        out = subprocess.run(['addr2line', '-e', lib, '-f', '-C', '-i', *own], capture_output=True, text=True,
                             stdin=subprocess.DEVNULL).stdout
    except OSError:
        return []
    lines = out.splitlines()
    where = []
    for name, at in zip(lines[::2], lines[1::2]):
        file, _, line = at.partition(' ')[0].rpartition(':')
        file = os.path.basename(file)
        if name.startswith(('guard_', 'core_', '??')) or file in ('guard.h', 'core.h', '??') or \
                re.match(r'\w?sim_(boot|step|run_until)$', name):
            continue
        name = 'main' if name.split('(')[0] == 'firmware_main' else name.split('(')[0]
        at = f'{name} ({file}:{line})'
        if where and where[-1].split(', again')[0] == at:       # it calls itself
            where[-1] = f'{at}, again and again'
        else:
            where.append(at)
    return where[:most] + (['...'] if len(where) > most else [])


class FirmwareLib:
    """One boot of a firmware: its own copy of the library at lib_path (its static variables from zero, as a boot
    of the chip leaves them), loaded as .lib; close() deletes the copy."""

    def __init__(self, lib_path):
        self._copy = _copy(lib_path)
        self.lib = C.CDLL(self._copy)

    def why(self):
        """How its firmware broke (ratasim/chip/guard.h): what it did and where, the innermost first; '' if it did
        not: it runs, it reset itself or its main() returned."""
        lib = self.lib
        if not hasattr(lib, 'guard_why') or not lib.guard_why():
            return ''
        number = lib.guard_signal()
        if lib.guard_why() == 4:
            what = 'it runs without waiting (a loop that polls nothing: no time passes for it)'
        elif lib.guard_overflow():
            what = 'its stack ran over'
        else:
            what = SIGNALS.get(number, signal.strsignal(number))
        pcs = (C.c_uint64 * 48)()
        n = lib.guard_trace(pcs, len(pcs))
        where = trace(self._copy, list(pcs[:n]))
        return what + (', in ' + ', called from '.join(where) if where else
                       ' (where is not known: its stack overwritten, or a call to nowhere)')

    def close(self):
        try:
            os.unlink(self._copy)
        except OSError:
            pass
