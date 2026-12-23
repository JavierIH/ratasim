"""What every simulated robot offers the simulator's shared parts, written down and checked.

The shared parts (ratasim/start.py: its makers' start steps; recorder.py and trace.py: its view, video and trace;
stopwatch.py; every runner's loop; tests/robots.py) use a robot (ratasim/ROBOT/robot.py, its class *Robot) and its
firmware (its class *Firmware) through these and nothing else:

    a robot
        model, data      its MuJoCo model and data (the maze and it)
        maze             the maze it is in (ratasim/maze.py)
        body             its body's id in model
        fw               its firmware (below)
        step()           a step of its firmware and its physics (most one millisecond); its firmware's state: 0
                         running, else stopped (halted, reset or faulted)
        pose()           (x mm, y mm, heading deg: 0 north, positive to the left)
        crashed()        the wall or post it touches (its geom's name), or None
        press(button, ms)    a button held (start.py's 'press'); one with no buttons raises ValueError
        cover(sensors, ms)   a hand in front of these sensors (ratasim/hand.py; start.py's 'hand')
        lift()           held in the air over where it stands (start.py's 'lift')
      and, where its makers' start needs them (start.py's steps):
        put_down(cell=(0, 0), heading_deg=0.0)   down in a cell (start.py's 'put_down'); a robot without it is put
                         in its start cell when it is made (ZoroBot3)
        send(line)       a line typed in its terminal (serial, Bluetooth)
        turn_wheel(side, turns, ms)   one of its wheels turned by hand, held up
        set_switches(value)   its function switches
        start_module(started)   its start/stop module told so by its remote
      and where the simulator can:
        boot(cause='power-on')   a power cycle: its firmware anew where it stands (the console's :reset; Ratatron)

    its firmware
        state            0 running, else stopped
        time_ms()        its simulated time (ms)
        received()       what it printed since the last call (str)
        close()          done with it (its library's copy removed)

Every robot follows it, Ratatron (ratasim/ratatron/) too. Shared parts that implement it: ratasim/body.py (a robot's
body in the maze), ratasim/fwlib.py (its firmware's library), ratasim/runner.py (its runner).

    problems(robot_class, firmware_class)   what of this a robot's classes do not follow (a list; empty: all)
"""
import ast
import inspect
import textwrap
from typing import Protocol, runtime_checkable

ATTRIBUTES = ('model', 'data', 'maze', 'body', 'fw')
# Each method and the calls the shared parts make of it (its arguments after self).
REQUIRED = {
    'step': [()],
    'pose': [()],
    'crashed': [()],
    'press': [('a button', 100)],
    'cover': [(('FL',), 300)],
    'lift': [()],
}
OPTIONAL = {
    'put_down': [((0, 0), 0.0), ()],
    'send': [('a line',)],
    'turn_wheel': [('r', 1.0, 400)],
    'set_switches': [(1,)],
    'start_module': [(True,)],
    'boot': [(), ('power-on',)],
}
FIRMWARE = {'time_ms': [()], 'received': [()], 'close': [()]}
FIRMWARE_ATTRIBUTES = ('state',)


@runtime_checkable
class Firmware(Protocol):
    state: int

    def time_ms(self) -> int: ...
    def received(self) -> str: ...
    def close(self) -> None: ...


@runtime_checkable
class Robot(Protocol):
    model: object
    data: object
    maze: object
    body: int
    fw: Firmware

    def step(self) -> int: ...
    def pose(self) -> tuple: ...
    def crashed(self) -> object: ...
    def press(self, button, ms=100) -> None: ...
    def cover(self, sensors, ms=300) -> None: ...
    def lift(self) -> None: ...


def assigned(cls):
    """The attributes a class's objects have: its own and its bases', and those set on self by their __init__s and by
    the methods these call (self._load ...)."""
    names = set(dir(cls))
    todo, done = [vars(c)['__init__'] for c in cls.__mro__ if '__init__' in vars(c)], set()
    while todo:
        f = todo.pop()
        if not inspect.isfunction(f) or f in done:
            continue
        done.add(f)
        try:
            tree = ast.parse(textwrap.dedent(inspect.getsource(f)))
        except (OSError, TypeError):        # no source: a class made at run time
            continue
        for t in ast.walk(tree):
            if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) and t.value.id == 'self':
                if isinstance(t.ctx, ast.Store):
                    names.add(t.attr)
                else:
                    todo.append(getattr(cls, t.attr, None))
    return names


def _calls(cls, methods, optional=False):
    out = []
    for name, calls in methods.items():
        f = getattr(cls, name, None)
        if f is None:
            if not optional:
                out.append(f'{name}: missing')
            continue
        if not callable(f):
            out.append(f'{name}: not a method')
            continue
        sig = inspect.signature(f)
        for args in calls:
            try:
                sig.bind(None, *args)
            except TypeError as e:
                out.append(f'{name}: {name}{sig} cannot be called with {args!r} ({e})')
    return out


def problems(robot_class, firmware_class):
    """What of the contract a robot's classes do not follow: a list of lines (empty: all)."""
    out = _calls(robot_class, REQUIRED) + _calls(robot_class, OPTIONAL, optional=True)
    have = assigned(robot_class)
    out += [f'{a}: not set by its __init__' for a in ATTRIBUTES if a not in have]
    out += [f'firmware {line}' for line in _calls(firmware_class, FIRMWARE)]
    have = assigned(firmware_class)
    out += [f'firmware {a}: not set by its __init__' for a in FIRMWARE_ATTRIBUTES if a not in have]
    return out


def classes(module):
    """A robot module's robot class and firmware class (their names end in Robot and Firmware)."""
    own = [v for v in vars(module).values() if inspect.isclass(v) and v.__module__ == module.__name__]
    robot = [c for c in own if c.__name__.endswith('Robot')]
    firmware = [c for c in own if c.__name__.endswith('Firmware')] or [   # or its package's (Ratatron's firmware.py)
        v for v in vars(module).values() if inspect.isclass(v) and v.__name__.endswith('Firmware')
        and v.__module__.startswith(module.__package__ + '.')]
    if len(robot) != 1 or len(firmware) != 1:
        raise ValueError(f'{module.__name__}: {len(robot)} *Robot and {len(firmware)} *Firmware classes, not one each')
    return robot[0], firmware[0]
