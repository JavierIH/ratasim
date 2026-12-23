"""What ratasim needs on this machine, checked: `ratasim doctor`. Each line OK, or what is missing, what it is for and
how to get it. Exits 1 if something every robot needs is missing (a C compiler, make, MuJoCo).

    ratasim doctor
"""
import importlib
import os
import shutil
import subprocess
import sys

from . import paths


def version(cmd):
    try:
        out = subprocess.run([cmd, '-dumpversion'], capture_output=True, text=True, timeout=10).stdout.strip()
        return int(out.split('.')[0])
    except (OSError, ValueError, subprocess.TimeoutExpired):
        return 0


def module(name):
    try:
        m = importlib.import_module(name)
        return getattr(m, '__version__', 'yes')
    except Exception:       # noqa: BLE001: a module that fails to load, whatever the reason, is not there
        return None


def egl():
    """MuJoCo's EGL renderer (headless runs, videos): '' if it works, else why not."""
    code = ("import os; os.environ['MUJOCO_GL']='egl'; import mujoco; "
            "c=mujoco.GLContext(64,64); c.make_current(); c.free()")
    r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=60)
    return '' if r.returncode == 0 else (r.stderr.strip().splitlines() or ['failed'])[-1]


def checks():
    """(needed by all?, what, ok, how to get it)"""
    py = sys.version_info
    yield True, f'Python {py.major}.{py.minor}', py >= (3, 11), \
        'Python 3.11 or later, MuJoCo\'s minimum (Ubuntu 22.04: sudo apt install python3.11-venv python3.11-tk)'
    mj = module('mujoco')
    yield True, f'MuJoCo ({mj})' if mj else 'MuJoCo', bool(mj), 'pip install -e .'
    yield True, 'make', bool(shutil.which('make')), 'sudo apt install build-essential'
    yield True, 'a C compiler (cc)', bool(shutil.which('cc') or shutil.which('gcc')), 'sudo apt install build-essential'
    yield False, 'a C++ compiler (Gamusino, UKMARSBOT, KERISE, Miniskybot, the MMkit)', bool(shutil.which('g++')), \
        'sudo apt install g++'
    gxx = version('g++')
    clang = max([version('clang++')] + [v for v in range(15, 26) if shutil.which(f'clang++-{v}')])
    yield False, f'C++23 for Fujin (g++ {gxx or "-"}, clang++ {clang or "-"})', gxx >= 13 or clang >= 15, \
        'g++ 13 or later (sudo apt install g++-13), or clang++ 15 or later'
    yield False, 'ffmpeg (videos: --record)', bool(shutil.which('ffmpeg')), 'sudo apt install ffmpeg'
    yield False, "Tk (the HUD's window)", bool(module('tkinter')), 'sudo apt install python3-tk (or --no-hud)'
    if mj:
        why = egl()
        yield False, "MuJoCo's EGL renderer (--headless, videos)" + (f': {why}' if why else ''), not why, \
            'sudo apt install libegl1 libgl1'
    yield False, "gmsh (meshes from robots' STEP models)", bool(module('gmsh')), \
        'pip install -e .[cad]; sudo apt install libglu1-mesa libxrender1 libxcursor1 libxft2 libxinerama1'
    from . import registry
    wanted = sum(paths.NEEDS.values(), []) + sum((list(r.needs) for r in registry.robots().values()), [])
    empty = [p for p in sorted(set(wanted)) if paths.empty(p)]
    yield False, 'the submodules' + (f' ({len(empty)} not downloaded: {", ".join(empty)})' if empty else ''), \
        not empty, 'each command asks for the ones it needs; all: ' + ' && '.join(paths.download(empty))
    from .zorobot import config as Z
    yield False, "ZoroBot3's 3D model (without it: drawn with simple shapes, its run the same)", \
        os.path.exists(Z.CAD_STEP), f'its Onshape document, exported as one STEP file to {Z.CAD_STEP} (docs/developers.md: Installing)'


def main(argv=None):
    bad = False
    for needed, what, ok, how in checks():
        print(f'{"OK     " if ok else ("MISSING" if needed else "missing")} {what}' + ('' if ok else f'\n          {how}'))
        bad |= needed and not ok
    print('\nmissing what every robot needs' if bad else '\nready (MISSING: what every robot needs; missing: some)')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
