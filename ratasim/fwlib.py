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


def make(fw_dir, lib, *variables, jobs=None):
    """Its library made (make -s -C fw_dir, only what a changed source needs), with make's variables ('NAME=value');
    returns lib, the library's path. One make at a time per build folder (a lock file in lib's): runs started together
    (ratasim matrix) would otherwise each relink it, and one copy it while another's linker is writing it."""
    os.makedirs(os.path.dirname(lib) or '.', exist_ok=True)
    with open(os.path.join(os.path.dirname(lib) or '.', '.make.lock'), 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        subprocess.run(['make', '-s'] + ([f'-j{jobs}'] if jobs else []) + ['-C', fw_dir] + list(variables),
                       check=True)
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
