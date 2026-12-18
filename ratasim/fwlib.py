"""A robot's firmware as a library: made when a source changed, and loaded anew for each boot.

Each robot's firmware (its makers' code on its simulated chip, ratasim/ROBOT/fw) is built by its fw/Makefile into a
shared library that its robot loads through ctypes. On the chip a boot starts its static variables from zero; a
library loaded twice from one path is loaded once, its variables as the last boot left them. So each boot
(FirmwareLib) loads its own copy of the library, and deletes it when closed. A robot's firmware class inherits from
FirmwareLib and declares its chip's functions (their argtypes and restype) on .lib.
"""
import ctypes as C
import fcntl
import os
import shutil
import subprocess
import tempfile


PACKAGE = os.path.dirname(os.path.abspath(__file__))


def make(fw_dir, lib, *variables, jobs=None):
    """Its library made (make -s -C fw_dir, only what a changed source needs), with make's variables ('NAME=value')
    and RATASIM, this package's folder (its shared parts, as ratasim/opencm3/, for a robot outside it);
    returns lib, the library's path. One make at a time per build folder (a lock file in lib's): runs started together
    (ratasim matrix) would otherwise each relink it, and one copy it while another's linker is writing it."""
    build = os.path.dirname(lib) or '.'
    os.makedirs(build, exist_ok=True)
    # Its sources' folders (its variables NAME_DIR=... and SKETCH=..., e.g. a fork of its makers' firmware): when
    # they are not the last build's, all of it is made again (make -B); make alone would keep objects newer than the
    # other sources.
    dirs = '\n'.join(v for v in variables if v.split('=', 1)[0].endswith('_DIR') or v.startswith('SKETCH='))
    stamp = os.path.join(build, '.' + os.path.basename(lib) + '.dirs')
    with open(os.path.join(build, '.make.lock'), 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            with open(stamp) as f:
                again = f.read() != dirs
        except OSError:
            again = False   # its first build here, or one from before this stamp
        if again:
            print(f'{os.path.basename(lib)}: its sources from {", ".join(dirs.split(chr(10)))}: made again')
        try:
            subprocess.run(['make', '-s'] + (['-B'] if again else []) + ([f'-j{jobs}'] if jobs else [])
                           + ['-C', fw_dir, f'RATASIM={PACKAGE}'] + list(variables), check=True)
        except FileNotFoundError:
            raise SystemExit("ratasim: 'make' was not found: install make and a C compiler (see README, Getting started)")
        except subprocess.CalledProcessError as e:
            raise SystemExit(f'ratasim: its firmware did not build (make -C {fw_dir}: exit {e.returncode}); '
                             "make's errors are above")
        with open(stamp, 'w') as f:
            f.write(dirs)
    return lib


class FirmwareLib:
    """One boot of a firmware: its own copy of the library at lib_path (its static variables from zero, as a boot
    of the chip leaves them), loaded as .lib; close() deletes the copy."""

    def __init__(self, lib_path):
        name = os.path.splitext(os.path.basename(lib_path))[0]
        tmp = tempfile.NamedTemporaryFile(prefix=name + '_', suffix='.so', delete=False)
        tmp.close()
        self._copy = tmp.name
        shutil.copyfile(lib_path, self._copy)
        self.lib = C.CDLL(self._copy)

    def close(self):
        try:
            os.unlink(self._copy)
        except OSError:
            pass
