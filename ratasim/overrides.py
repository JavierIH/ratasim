"""--set NAME=VALUE (every robot, repeatable): one of its numbers changed for this run, without editing its files.

    ratasim zorobot --set MOTOR_R_OHM=3.1 --set TIRE_FRICTION=0.9 ...
    ratasim starter --set nezumibot.config.BATTERY_V=8.0
    ratasim zorobot --set robot.IR_SIGMA_DEG=2.0

NAME alone is in its config.py; a dotted one is a module of its package (robot.IR_SIGMA_DEG), or of ratasim's
(nezumibot.config.BATTERY_V). VALUE is a Python literal (3.1, (1, 2), 'text'; anything else: the text). The name must
exist, and a number stays a number. Set before its robot is made, so what is made from it then follows (its motors,
its model); a value its module computed from another when it was imported does not: set that one too. Each is
printed when the run starts, and is in its --json result.
"""
import ast
import importlib
import numbers
import sys

APPLIED = {}    # 'module.NAME': value, this run's


def split(args):
    """args without its --set options, and their NAME=VALUE texts."""
    rest, sets = [], []
    it = iter(args)
    for a in it:
        if a == '--set':
            v = next(it, None)
            if v is None:
                raise SystemExit('ratasim: --set needs NAME=VALUE')
            sets.append(v)
        elif a.startswith('--set='):
            sets.append(a[len('--set='):])
        else:
            rest.append(a)
    return rest, sets


def _module(package, path):
    for name in (f'{package}.{path}', f'ratasim.{path}'):
        try:
            return importlib.import_module(name)
        except ModuleNotFoundError:
            continue
    raise SystemExit(f'ratasim: --set: no module {path!r} (in {package} or ratasim)')


def apply(package, sets):
    """Each NAME=VALUE set in package's modules (package: the robot's, as 'ratasim.zorobot')."""
    for text in sets:
        if '=' not in text:
            raise SystemExit(f'ratasim: --set {text}: not NAME=VALUE')
        name, value = (s.strip() for s in text.split('=', 1))
        path, _, attr = name.rpartition('.')
        module = _module(package, path or 'config')
        if not hasattr(module, attr):
            raise SystemExit(f'ratasim: --set: {module.__name__} has no {attr}')
        try:
            new = ast.literal_eval(value)
        except (ValueError, SyntaxError):
            new = value
        old = getattr(module, attr)
        if isinstance(old, numbers.Number) and not isinstance(old, bool):
            if not isinstance(new, numbers.Number) or isinstance(new, bool):
                raise SystemExit(f'ratasim: --set {name}: {value!r} is not a number ({attr} is {old!r})')
            if isinstance(old, float):
                new = float(new)
        setattr(module, attr, new)
        APPLIED[f'{module.__name__}.{attr}'] = new
        print(f'set: {module.__name__}.{attr} = {new!r} (was {old!r})', file=sys.stderr)
