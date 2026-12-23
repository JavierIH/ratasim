"""--set NAME=VALUE (every robot, repeatable): one of its numbers changed for this run, without editing its files.

    ratasim zorobot --set MOTOR_R_OHM=3.1 --set TIRE_FRICTION=0.9 ...
    ratasim starter --set BATTERY_V=8.0
    ratasim zorobot --set robot.IR_SIGMA_DEG=2.0

NAME alone is in its config.py (or in a config that one imports); a dotted one is in a module of its package
(robot.IR_SIGMA_DEG), or of ratasim's (nezumibot.config.BATTERY_V). VALUE is a Python literal (3.1, (1, 2), 'text'; anything else: the text). The name must
exist, and a number stays a number. Set before its robot is made, so what is made from it follows: its motors, its
model, and what its config.py computes from it (UKMARSBOT's motor resistance from its mass: follow()), printed with
it. In any other module than a config.py, what that module computed from it when imported does not: set that one too.
Each is printed when the run starts, and is in its --json result.
"""
import ast
import difflib
import importlib
import numbers
import sys
import types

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


class _Set(ast.NodeTransformer):
    """A module's code with each assignment to one of names followed by its new value (__set__[name])."""

    def __init__(self, names):
        self.names = names

    def _own(self, node):       # a function's or a class's names are its own
        return node
    visit_FunctionDef = visit_AsyncFunctionDef = visit_ClassDef = visit_Lambda = _own

    def _assigned(self, node):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            names = {(a.asname or a.name).split('.')[0] for a in node.names}
        else:
            names = {n.id for n in ast.walk(node) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
        again = [ast.parse(f'{n} = __set__[{n!r}]').body[0] for n in sorted(names & set(self.names))]
        return [node] + again
    visit_Assign = visit_AnnAssign = visit_AugAssign = visit_Import = visit_ImportFrom = _assigned


def follow(module, new):
    """A config module's values set (new: {name: value}) and what it computes from them made again: its code run
    again, each new value, and each one set before, in place of its own. Returns {name: (was, now)} of the others that
    changed."""
    before = dict(vars(module))
    new = {**before.get('__set__', {}), **new}
    with open(module.__file__, encoding='utf-8') as f:
        tree = ast.fix_missing_locations(_Set(new).visit(ast.parse(f.read())))
    module.__set__ = new
    exec(compile(tree, module.__file__, 'exec'), vars(module))      # noqa: S102: its own code, as its import ran it
    for name, value in new.items():
        setattr(module, name, value)        # one that its code does not assign by name
    return {n: (before.get(n), v) for n, v in vars(module).items()
            if n not in new and n.isupper() and not _same(before.get(n), v)}


def _same(a, b):
    if type(a) is type(b) and hasattr(a, '__dict__') and not callable(a):      # an object: what it holds
        a, b = vars(a), vars(b)
    return repr(a) == repr(b)


def _value(name, old, value):
    """VALUE as Python reads it, a number kept a number of its type."""
    try:
        new = ast.literal_eval(value)
    except (ValueError, SyntaxError):
        new = value
    if isinstance(old, numbers.Number) and not isinstance(old, bool):
        if not isinstance(new, numbers.Number) or isinstance(new, bool):
            raise SystemExit(f'ratasim: --set {name}: {value!r} is not a number (it is {old!r})')
        if isinstance(old, float):
            new = float(new)
    return new


def _short(v):
    text = f'{v:.6g}' if isinstance(v, float) else repr(v)
    return text if len(text) <= 40 else text[:37] + '...'


def find(package, name):
    """Where a --set name is: (its module, its name there). Refused with the nearest names if there is none."""
    path, _, attr = name.rpartition('.')
    module = _module(package, path or 'config')
    if hasattr(module, attr):
        return module, attr
    configs = [module]
    if not path:
        configs += [m for m in vars(module).values() if isinstance(m, types.ModuleType) and m.__name__.endswith('.config')]
    for m in configs[1:]:
        if hasattr(m, attr):
            return m, attr
    known = [n for m in configs for n in vars(m) if n.isupper()]
    near = difflib.get_close_matches(attr, known, 4, 0.5)
    raise SystemExit(f'ratasim: --set: {module.__name__} has no {attr}' + (f' (it has {", ".join(near)})' if near else ''))


def apply(package, sets):
    """Each NAME=VALUE set in package's modules (package: the robot's, as 'ratasim.zorobot'): those of config
    modules first, whatever their order, since importing another (robot.IR_SIGMA_DEG) makes things from them."""
    configs, others = {}, []
    for text in sets:
        if '=' not in text:
            raise SystemExit(f'ratasim: --set {text}: not NAME=VALUE')
        name, value = (s.strip() for s in text.split('=', 1))
        if '.' not in name or name.split('.')[-2] == 'config':
            module, attr = find(package, name)
            configs.setdefault(module, {})[attr] = _value(name, getattr(module, attr), value)
        else:
            others.append((name, value))

    def tell(module, attr, new, was):
        APPLIED[f'{module.__name__}.{attr}'] = new
        print(f'set: {module.__name__}.{attr} = {new!r} (was {was!r})', file=sys.stderr)

    for module, new in configs.items():
        was = {attr: getattr(module, attr) for attr in new}
        moved = follow(module, new)
        for attr, v in new.items():
            tell(module, attr, v, was[attr])
        if moved:
            print('     and, computed from it: ' + ', '.join(f'{n} = {_short(v)} (was {_short(w)})'
                                                           for n, (w, v) in moved.items()), file=sys.stderr)
    for name, value in others:
        module, attr = find(package, name)
        was = getattr(module, attr)
        new = _value(name, was, value)
        setattr(module, attr, new)
        tell(module, attr, new, was)
