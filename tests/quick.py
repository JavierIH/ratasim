"""The quick checks: under a minute, no robot's own firmware built (only the starter's). Run before the robots' runs
(tests/robots.py).

    python tests/quick.py

- every robot's classes against ratasim/contract.py;
- every robot's declaration (its package's ROBOT, ratasim/registry.py) well formed, its runner there, and every
  checked robot in CI and in the reference runs;
- every maze (the bundled ones and the 525 classic ones) parses, and its text comes back as it was read;
- the sensors' rays against MuJoCo's own;
- the stopwatch's runs and times, and a run's --json result;
- firmware builds: a source folder or a Makefile changed means a full build (fwlib.make's stamp).

Prints each check and exits 1 if one fails. What needs a submodule that is not downloaded is left out, and said.
"""
import contextlib
import importlib
import importlib.util
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
os.environ.setdefault('MUJOCO_GL', 'egl')

FAILS = []
LEFT_OUT = set()        # the submodules whose robots or mazes were left out


def here(robot):
    """Whether a robot's submodules are downloaded (if not, its checks are left out)."""
    from ratasim import paths
    missing = [n for n in robot.needs if paths.empty(n)]
    LEFT_OUT.update(missing)
    return not missing


def check(name):
    def wrap(f):
        try:
            problems = f() or []
        except Exception as e:      # a check that breaks is a failed check
            problems = [f'{type(e).__name__}: {e}']
        print(f'{"OK  " if not problems else "FAIL"} {name}')
        for p in problems:
            print(f'     {p}')
        FAILS.extend(problems)
        return f
    return wrap


def robots():
    import robots as R
    return list(R.ROBOTS)


@check('the registry: every robot declared, and in CI')
def lists():
    from ratasim import registry
    import reference
    import robots as R
    out = []
    every = registry.robots()
    for slug, r in every.items():
        for key, kind in (('name', str), ('maker', str), ('chip', str), ('about', str), ('order', int),
                          ('needs', list), ('modes', list), ('matrix', list), ('flash', bool)):
            if not isinstance(r[key], kind):
                out.append(f'{slug}: its {key} is not a {kind.__name__}')
        for i, run in enumerate(r.matrix):
            if len(run) not in (4, 5):
                out.append(f'{slug}: its matrix run {run!r} is not (name, options, seconds, seeded[, after])')
            elif len(run) == 5 and not (r.flash and run[4] in [m[0] for m in r.matrix[:i] if len(m) == 4]):
                out.append(f'{slug}: its matrix run {run[0]} goes on from {run[4]!r}: no run of its before it, or no flash')
        if r.check and not {'args', 'short_s'} <= set(r.check):
            out.append(f'{slug}: its check has no args or short_s')
        config = importlib.util.find_spec(r.module + '.config')
        for name in r.dirs:         # --fw's variable, and the others
            if not config or f"environ.get('{name}'" not in open(config.origin, encoding='utf-8').read():
                out.append(f'{slug}: its config.py does not read {name}, of its dirs')
        if importlib.util.find_spec(r.run) is None:
            out.append(f'{slug}: no runner {r.run}')
    for slug in R.ROBOTS:
        if slug not in every:
            out.append(f'tests/robots.py checks {slug}, not a robot of the registry')
    ci = open(os.path.join(os.path.dirname(HERE), '.github', 'workflows', 'ci.yml')).read()
    in_ci = set(re.search(r'robot: \[([^\]]*)\]', ci).group(1).replace(' ', '').split(','))
    for slug in sorted(set(R.ROBOTS) - in_ci):
        out.append(f'{slug} is not in .github/workflows/ci.yml')
    for slug in sorted(set(R.ROBOTS) - set(reference.ROBOTS)):
        out.append(f'{slug}: no reference_s in its check (tests/reference.py)')
    return out


@check('every robot follows ratasim/contract.py')
def contract():
    from ratasim import contract as K, registry
    out = []
    for name in filter(lambda n: here(registry.get(n)), robots()):
        found = K.problems(*K.classes(importlib.import_module(registry.get(name).module + '.robot')))
        out += [f'{name}: {p}' for p in found]
    return out


@check('every maze parses, and its text comes back as read')
def mazes():
    from ratasim.maze import Maze, maze_names
    names = maze_names()
    out = []
    for name, path in names.items():
        m = Maze.load(path)
        again = Maze.parse(m.text())
        if again.walls != m.walls:
            out.append(f'{name}: its walls differ once written and read again')
    if len(names) < 6:
        LEFT_OUT.add('external/mazefiles')
    return out


@check('a maze that is not one is refused; one with its goal walled off is warned of')
def bad_mazes():
    from ratasim.maze import Maze, maze_path
    out = []
    with tempfile.NamedTemporaryFile('w', suffix='.txt', delete=False) as f:
        f.write('hello\n')
    try:
        maze_path(f.name)
        out.append('a file that is not a maze was taken')
    except SystemExit:
        pass
    finally:
        os.unlink(f.name)
    m = Maze()
    for (x, y) in m.goal():
        for d in (1, 2, 4, 8):
            m.set(x, y, d)
    if not any('cannot be reached' in p for p in m.problems()):
        out.append('a goal walled in was not warned of')
    if Maze.generate(seed=1).problems():
        out.append(f'a generated maze has problems: {Maze.generate(seed=1).problems()}')
    return out


@check("the sensors' rays (ratasim/rays/rays.c) are MuJoCo's, bit for bit, with a hand in their way too")
def rays():
    import random
    import mujoco
    import numpy as np
    from ratasim.hand import Hand
    from ratasim.ir import FAR_MM, Hits, in_plane
    from ratasim.maze import Maze
    from ratasim.model import MM, WALL_GROUP
    from ratasim.starter import model
    m = mujoco.MjModel.from_xml_string(model.scene_xml(Maze.generate(seed=1)))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    body = m.body('robot').id
    hits = Hits(m, d, body)
    hand = Hand(m, d)
    site = m.site('ir_FL').id
    rng = random.Random(1)
    group, geom, n = np.zeros(6, np.uint8), np.zeros(1, np.int32), np.zeros(3)
    group[WALL_GROUP] = 1

    def his(o, v):
        dist = mujoco.mj_ray(m, d, o, v, group, 1, body, geom, n)
        return (dist / MM, abs(n[0] * v[0] + n[1] * v[1] + n[2] * v[2])) if dist >= 0 else (FAR_MM, 1.0)
    out = []
    for i in range(4000):
        a, up = rng.choice((rng.uniform(-4, 4), rng.randrange(8) * math.pi / 4)), rng.gauss(0, 0.05)
        o = np.array([rng.uniform(-0.05, 2.93), rng.uniform(-0.05, 2.93), rng.uniform(0.002, 0.06)])
        v = np.array([math.cos(a) * math.cos(up), math.sin(a) * math.cos(up), math.sin(up)])
        if hits(o, v) != his(o, v):
            out.append(f'a ray from {o} to {v}: {hits(o, v)}, MuJoCo {his(o, v)}')
    degs = tuple(range(-60, 61, 3))
    for i in range(400):
        d.qpos[:2] = rng.uniform(0.02, 2.86), rng.uniform(0.02, 2.86)
        if i % 4 == 0:
            mujoco.mj_kinematics(m, d)
            hand.cover([(d.site_xpos[site].copy(), in_plane(d.site_xmat[site], 1.5))], 5.0 * (i % 16))
        elif i % 4 == 1:
            hand.away()
        mujoco.mj_kinematics(m, d)
        o, rot = d.site_xpos[site], d.site_xmat[site]
        if list(zip(*hits.fan(site, degs, 1.5))) != [his(o, in_plane(rot, 1.5 + math.radians(a))) for a in degs]:
            out.append(f'a fan from {d.site_xpos[site]}: not MuJoCo\'s')
    return out[:5]


@check('the stopwatch: a run from the start cell to the goal')
def stopwatch():
    from ratasim.maze import Maze
    from ratasim.stopwatch import Stopwatch
    said = []
    w = Stopwatch(Maze(), say=said.append)
    w.update(0, (90, 90))
    w.update(1000, (90, 270))            # leaves the start cell
    w.update(5000, (7 * 180 + 90, 7 * 180 + 90))
    out = []
    if w.goals != [(1, 4000, 5000)]:
        out.append(f'its runs at the goal: {w.goals}, not [(1, 4000, 5000)]')
    if len(said) != 2:
        out.append(f'it said {said}')
    return out


@check("a run's --json result")
def json_result():
    from ratasim.maze import Maze
    from ratasim.runner import Runner
    from ratasim.stopwatch import Stopwatch
    run = Runner.__new__(Runner)
    pose = [90.0, 270.0, 0.0]
    run.r = types.SimpleNamespace(pose=lambda: pose, fw=types.SimpleNamespace(time_ms=lambda: 12345),
                                  maze=Maze())
    run.a = types.SimpleNamespace(maze='oshwdem2026', seed=3)
    run.title, run.t0, run.stopped = 'a robot', 0.0, None
    run.clock = Stopwatch(Maze(), say=lambda s: None)
    run.clock.goals = [(1, 4000, 5000)]
    run.clock.runs = 1
    run.touches = [(3000, 'post_1_1_0', [180, 180, 45])]
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'r.json')
        run.write_json(path)
        r = json.load(open(path))
    want = {'maze': 'oshwdem2026', 'seed': 3, 'simulated_s': 12.345, 'runs': 1,
            'at_goal': [{'run': 1, 'time_s': 4.0, 'at_s': 5.0}],
            'touches': [{'at_s': 3.0, 'geom': 'post_1_1_0', 'pose': [180, 180, 45]}]}
    return [f'{k}: {r.get(k)!r}, not {v!r}' for k, v in want.items() if r.get(k) != v]


@check('--set: a number changed, a wrong name or type refused')
def sets():
    from ratasim import overrides
    from ratasim.nezumibot import config as N
    out = []
    rest, found = overrides.split(['--maze', 'x', '--set', 'BATTERY_V=8', '--set=GEAR_EFFICIENCY=0.5'])
    if rest != ['--maze', 'x'] or found != ['BATTERY_V=8', 'GEAR_EFFICIENCY=0.5']:
        out.append(f'split: {rest} {found}')
    was = N.BATTERY_V, N.GEAR_EFFICIENCY
    try:
        overrides.apply('ratasim.nezumibot', found)
        if (N.BATTERY_V, N.GEAR_EFFICIENCY) != (8.0, 0.5) or not isinstance(N.BATTERY_V, float):
            out.append(f'not set: {N.BATTERY_V!r} {N.GEAR_EFFICIENCY!r}')
        for bad in ('NO_SUCH=1', 'BATTERY_V=high', 'BATTERY_V', 'config.NO_SUCH=1', 'nomodule.X=1'):
            try:
                overrides.apply('ratasim.nezumibot', [bad])
                out.append(f'{bad}: not refused')
            except SystemExit:
                pass
    finally:
        N.BATTERY_V, N.GEAR_EFFICIENCY = was
        overrides.APPLIED.clear()
    # In a process of its own (its modules not imported yet): a config value set after one of another module, which
    # is made from the config; what a config computes from a value follows, and what the robot is made of.
    import subprocess
    code = '''
from ratasim import overrides
overrides.apply('ratasim.zorobot', ['robot.IR_FAR_MM=300', 'MOTOR_KE=0.002'])
from ratasim.zorobot import config, robot
assert robot.IR_FAR_MM == 300 and robot.MOTOR.ke == 0.002, vars(robot.MOTOR)
assert robot.MOTOR.friction_nm == config.MOTOR_FRICTION_NM and abs(config.MOTOR_FRICTION_NM - 0.0004) < 1e-9, 'its friction'
overrides.apply('ratasim.starter', ['WHEEL_RADIUS_MM=30'])
from ratasim.starter import config, robot
assert abs(config.MICROMETERS_PER_TICK - 156.74) < 0.01 and abs(robot.StarterRobot.START_Z_M - 0.0302) < 1e-9, 'a wheel'
'''
    r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True,
                       env=dict(os.environ, PYTHONPATH=os.path.dirname(HERE)))
    if r.returncode:
        out.append((r.stderr.strip().splitlines() or ['?'])[-1])
    return out


@check('every config.py run again as it is comes out as it was (--set does it)')
def follows():
    from ratasim import overrides, registry
    out = []
    for slug, r in registry.robots().items():
        if here(r) and importlib.util.find_spec(r.module + '.config'):
            moved = overrides.follow(importlib.import_module(r.module + '.config'), {})
            out += [f'{slug}: {n} was {a!r}, now {b!r}' for n, (a, b) in moved.items()]
    return out


@check('the bench: a step and the IR sweep as CSV (the starter)')
def bench():
    import io
    from ratasim import bench as B
    robot, module, config = B.make('starter')
    out = []
    try:
        step, ir = io.StringIO(), io.StringIO()
        B.drive(robot, module, config, (0.5, 0.5), 100, False, step)
        rows = step.getvalue().splitlines()
        if len(rows) != 152 or not rows[0].startswith('t_ms,'):
            out.append(f'step: {len(rows)} lines')
        elif float(rows[100].split(',')[7]) <= 50:
            out.append(f'step: not moving after 100 ms ({rows[100]})')
        B.ir(robot, ir)
        rows = ir.getvalue().splitlines()
        if len(rows) < 50 or 'nan' in rows[1]:
            out.append(f'ir: {rows[:2]}')
        far = io.StringIO()
        B.drive(robot, module, config, (1.0, 1.0), 3000, False, far)
        y = float(far.getvalue().splitlines()[-1].split(',')[12])
        if y < 16 * 180:
            out.append(f'a long step stopped at y {y:.0f} mm: at a wall')
    finally:
        robot.fw.close()
    return out


@check('the fit: a motor resistance found again from a bench run made with it (the starter)')
def fitting():
    import io
    import csv as C
    import numpy as np
    from ratasim import bench, fit as F
    f = F.Fit('starter', 'step', 'speed_mm_s', 0.5, 300, False, ['MOTOR_R_OHM'])
    was = f.start[0]
    try:
        f.module.MOTOR.r_ohm = was * 1.3
        out = io.StringIO()
        bench.drive(f.robot, f.module, f.config, (0.5, 0.5), 300, False, out)
        rows = list(C.DictReader(io.StringIO(out.getvalue())))
        t = np.array([float(r['t_ms']) for r in rows])
        v = np.array([float(r['speed_mm_s']) for r in rows])
        best, _ = F.nelder_mead(lambda x: f.rms(np.exp(x), t, v), np.log([was]), 20)
        found = float(np.exp(best[0]))
        return [] if abs(found / (was * 1.3) - 1) < 0.03 else [f'found {found:.3g} ohm, not {was * 1.3:.3g}']
    finally:
        f.set([was])
        f.robot.fw.close()


@check('files made once: one process makes them, the others wait; a file cut short is not left')
def made():
    import subprocess
    from ratasim.made import alone, whole
    out = []
    with tempfile.TemporaryDirectory() as d:
        code = ('import os, sys, time\n'
                'from ratasim.made import alone, whole\n'
                'd = sys.argv[1]\n'
                '@alone(d)\n'
                'def ensure():\n'
                '    if not os.path.exists(d + "/mesh"):\n'
                '        with whole(d + "/mesh", "w") as f:\n'
                '            f.write("half"); f.flush(); time.sleep(0.2); f.write(" and half")\n'
                '        open(d + "/log", "a").write("made\\n")\n'
                '    return open(d + "/mesh").read()\n'
                'sys.exit(ensure() != "half and half")\n')
        env = dict(os.environ, PYTHONPATH=os.path.dirname(HERE))
        runs = [subprocess.Popen([sys.executable, '-c', code, d], env=env) for _ in range(4)]
        if any([p.wait() for p in runs]):
            out.append('a run read a file not whole')
        n = len(open(os.path.join(d, 'log')).readlines())
        if n != 1:
            out.append(f'made {n} times')
        with alone(d), alone(d):        # its own folder's again, from inside: no wait for itself
            pass
        path = os.path.join(d, 'cut')
        try:
            with whole(path) as f:
                f.write(b'half')
                raise KeyboardInterrupt
        except KeyboardInterrupt:
            pass
        left = [n for n in os.listdir(d) if n.startswith('cut')]
        if left:
            out.append(f'a write cut short left {left}')
    return out


def ratasim(*args, cwd=None, **env):
    """`ratasim ARGS` run from a folder: (its exit code, what it printed)."""
    import subprocess
    env = dict(os.environ, PYTHONPATH=os.path.dirname(HERE), **env)
    keyboard, _ = pipe = os.pipe()      # nobody types on it: what reads it waits for ever, as at a terminal
    try:
        r = subprocess.run([sys.executable, '-m', 'ratasim', *args], capture_output=True, text=True, cwd=cwd,
                           env=env, timeout=100, stdin=keyboard)
        return r.returncode, r.stdout + r.stderr
    except subprocess.TimeoutExpired:
        return None, 'it hung'
    finally:
        for fd in pipe:
            os.close(fd)


BROKEN = {      # a firmware's main.c, its exit code, what is said of it
    'a bad pointer': ('int *p;\nvoid plan(void) {\n  *p = 3;\n}\nint main(void) { hal_delay_ms(50); plan(); }', 1,
                      r'firmware fault: a bad pointer, in plan \(main\.c:4\), called from main \(main\.c:6\)'),
    'its stack run over': ('int deep(int n) { volatile char a[999]; a[0] = n; return deep(n + 1) + a[0]; }\n'
                           'int main(void) { hal_delay_ms(50); return deep(0); }', 1,
                           r'firmware fault: its stack ran over, in deep \(main\.c:2\)'),
    'in its interrupt': ('int *p;\nvoid tick(void) { if (hal_ms() > 50) *p = 1; }\n'
                         'int main(void) { hal_on_tick(tick); while (1) hal_delay_ms(9); }', 1,
                         r'firmware fault: a bad pointer, in tick \(main\.c:3\)'),
    'its stack overwritten': ('#include <string.h>\n__attribute__((noinline)) '
                              'void fill(char *b, int n) { memset(b, 65, n); }\n'
                              '__attribute__((noinline)) int f(int n) { char b[8]; fill(b, n); return b[3]; }\n'
                              'int main(void) { hal_delay_ms(50); return f(200) + 1; }', 1, 'firmware fault: '),
    'a loop that never waits': ('volatile int n;\nint main(void) { hal_delay_ms(50); hal_printf("no end"); '
                                'while (n >= 0) n = 1; }', 1,
                                r'no end\n.*firmware hung: it runs without waiting .*, in main \(main\.c:3\)'),
    'its main() ended': ('int main(void) { hal_delay_ms(50); return 0; }', 0, r'firmware halted: its main\(\) ended'),
}


@check("a firmware that breaks: said how and where, its run ended (the starter's)")
def broken():
    from concurrent.futures import ThreadPoolExecutor
    out = []

    def one(item):
        what, (code, exits, said) = item
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, 'main.c'), 'w') as f:
                f.write('#include "hal.h"\n' + code + '\n')
            got, text = ratasim('starter', '--fw', '.', '--headless', '--echo', '--max-s', '3', cwd=d,
                                RATASIM_HANG_S='1')
        if got != exits or not re.search(said, text):
            out.append(f'{what}: exit {got}, {text.strip().splitlines()[-3:]}')
    with ThreadPoolExecutor(4) as ex:
        list(ex.map(one, BROKEN.items()))
    return out


@check('a firmware in C++, with src/, include/ and a ratasim.mk (the starter)')
def cpp():
    out = []
    with tempfile.TemporaryDirectory() as d:
        for name, text in {
                'src/main.cpp': '#include <cstdio>\n#include "hal.h"\n#include "pid.hpp"\nstatic Pid pid(2);\n'
                                'int main() { printf("pid %d\\n", pid.step(OFFSET)); puts("puts"); }\n',
                'include/pid.hpp': 'struct Pid { explicit Pid(int k) : k(k) {} int step(int e); int k; };\n',
                'lib/pid.cc': '#include "pid.hpp"\nint Pid::step(int e) { return k * e; }\n',
                'ratasim.mk': 'SRC += $(STARTER_FW_DIR)/lib/pid.cc\nCPPFLAGS += -DOFFSET=21\n'}.items():
            os.makedirs(os.path.dirname(os.path.join(d, name)), exist_ok=True)
            with open(os.path.join(d, name), 'w') as f:
                f.write(text)
        got, text = ratasim('starter', '--fw', d, '--headless', '--echo', '--max-s', '1')
        if got or 'pid 42\n' not in text or '| puts\n' not in text:
            out.append(f'exit {got}: {text.strip().splitlines()[-4:]}')
    return out


SKETCH = {      # an Arduino sketch in two tabs, on a 32-bit board: timers, pin changes and what its pins read
    'mini.ino': '''#include <TimerOne.h>
volatile int ticks = 0, edges = 0, ms = 0;
ISR(PCINT2_vect) { edges++; }
void tick() { ticks++; }
void setup() {
  Serial.begin(115200);
  const int wall = digitalRead(12);
  PCICR |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT18);
  TCCR2A = _BV(WGM21), TCCR2B = _BV(CS22), OCR2A = 249, TIMSK2 = _BV(OCIE2A);     // 1 kHz
  Timer1.initialize(500);
  Timer1.attachInterrupt(tick);
  analogReadResolution(12);
  digitalWrite(8, HIGH);
  analogWrite(5, 128);
  delay(200);
  cli();
  report(String("int ") + (int)sizeof(int) + " ticks " + ticks + " ms " + ms);
  report(String("edges ") + (edges > 100) + " battery " + analogRead(A6) + " wall " + wall);
}
void loop() {}
''',
    'report.ino': 'ISR(TIMER2_COMPA_vect) { ms++; }\nvoid report(String s) { Serial.println(s); }\n',
    'wiring.h': 'board(3.3, 12);\nmotor_dir(LEFT, 5, 8);\nencoder(LEFT, 2, 4);\n'
                'digital_ir(SL, 12, 100);\nbattery(A6, 0.25);\n'}


AVR = {         # and an Uno's: its left motor's PWM by timer 1's registers, at 20 kHz, its right one's by analogWrite
    'avr.ino': '''volatile long left = 0, right = 0;
volatile int matches = 0;
void onLeft() { left++; }
void onRight() { right++; }
ISR(TIMER0_COMPA_vect) { matches++; }
void setup() {
  Serial.begin(115200);
  attachInterrupt(0, onLeft, RISING);
  attachInterrupt(1, onRight, RISING);
  OCR0A = 100;
  TIMSK0 |= _BV(OCIE0A);        // beside millis(), every 1.024 ms
  DDRB |= _BV(PB1);
  TCCR1A = _BV(COM1A1) | _BV(WGM11), TCCR1B = _BV(WGM13) | _BV(CS10);
  ICR1 = 400, OCR1A = 200;
  delay(1);
  analogWrite(6, 128);
  delay(150);
  TIMSK0 = 0;
  int sum = 30000;
  sum += 10000;
  const unsigned long t0 = millis();
  TCCR0B = _BV(CS00);           // timer 0 with no prescaler: millis() 64 times as fast
  delayMicroseconds(1000);
  const int fast = millis() - t0;
  Serial.println(String("left ") + left + " right " + right + " matches " + matches + " sum " + sum + " fast " + fast);
}
void loop() {}
''',
    'wiring.h': 'motor_dir(LEFT, 9, 7, LOW);\nmotor_dir(RIGHT, 6, 8, LOW);\nencoder(LEFT, 2, 4);\nencoder(RIGHT, 3, 5);\n'}


@check('an Arduino sketch: the example at the goal, and one with tabs, timers and pin changes (the starter)')
def sketch():
    out = []
    got, text = ratasim('starter', '--fw', 'sketch', '--headless', '--echo', '--max-s', '25', '--maze', 'stairs',
                        '--expect', 'clean')
    if got:
        out.append(f'the example: exit {got}: {text[-400:]}')
    with tempfile.TemporaryDirectory() as d:
        for name, text in SKETCH.items():
            with open(os.path.join(d, name), 'w') as f:
                f.write(text)
        got, text = ratasim('starter', '--fw', d, '--headless', '--echo', '--max-s', '1')
        said = re.search(r'int 4 ticks (\d+) ms (\d+)\n.*edges 1 battery (\d+) wall 0', text)
        if got or not said or [abs(int(n) - want) > off for n, want, off in
                               zip(said.groups(), (400, 200, 2296), (1, 1, 40))] != [False] * 3:
            out.append(f'its timers and pins: exit {got}: {text[-600:]}')
        for name in SKETCH:
            os.remove(os.path.join(d, name))
        for name, text in AVR.items():
            with open(os.path.join(d, name), 'w') as f:
                f.write(text)
        got, text = ratasim('starter', '--fw', d, '--headless', '--echo', '--max-s', '1')
        said = re.search(r'left (\d+) right (\d+) matches (\d+) sum -25536 fast (\d+)', text)
        left, right, matches, fast = map(int, said.groups()) if said else (0, 0, 0, 0)
        if got or not 100 < left < 1.1 * right < 1.21 * left or abs(matches - 147) > 2 or abs(fast - 64) > 2:
            out.append(f"an Uno's registers: exit {got}: {text[-600:]}")
        os.remove(os.path.join(d, 'wiring.h'))
        got, text = ratasim('starter', '--fw', d, '--headless')
        if not got or 'a sketch needs a wiring.h' not in text:
            out.append(f'without its wiring.h: exit {got}: {text[-300:]}')
    return out


CUBE_MAIN = r'''#include "main.h"
#include <stdio.h>
#include <string.h>
UART_HandleTypeDef huart2;
TIM_HandleTypeDef htim1, htim3;
static volatile int ticks, edges, left;
void Error_Handler(void) { while (1) {} }
void SysTick_Handler(void) { HAL_IncTick(); }
void TIM3_IRQHandler(void) { HAL_TIM_IRQHandler(&htim3); }
void EXTI0_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0); }
void EXTI1_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1); }
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h) { ticks += h->Instance == TIM3; }
void HAL_GPIO_EXTI_Callback(uint16_t pin) {
  const int a = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0), b = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
  left += (pin == GPIO_PIN_0 ? a != b : a == b) ? 1 : -1, edges++;
}
int main(void) {
  HAL_Init();
  huart2.Instance = USART2, huart2.Init.BaudRate = 115200;
  HAL_UART_Init(&huart2);
  GPIO_InitTypeDef pins = {.Pin = GPIO_PIN_0 | GPIO_PIN_1, .Mode = GPIO_MODE_IT_RISING_FALLING};
  HAL_GPIO_Init(GPIOB, &pins);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn), HAL_NVIC_EnableIRQ(EXTI1_IRQn), HAL_NVIC_EnableIRQ(TIM3_IRQn);
  htim3.Instance = TIM3, htim3.Init.Prescaler = 15, htim3.Init.Period = 499;            // 16 MHz: 2 kHz
  HAL_TIM_Base_Init(&htim3), HAL_TIM_Base_Start_IT(&htim3);
  htim1.Instance = TIM1, htim1.Init.Period = 999;
  HAL_TIM_PWM_Init(&htim1);
  TIM_OC_InitTypeDef pwm = {.OCMode = TIM_OCMODE_PWM1, .Pulse = 300};
  HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1), HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1), HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_Delay(199);
  TIM1->CCR1 = TIM1->CCR3 = 0;
  char text[80];
  snprintf(text, sizeof text, "ticks %d edges %d left %d\r\n", ticks, edges, left);
  HAL_UART_Transmit(&huart2, (uint8_t *)text, strlen(text), 100);
  while (1) HAL_Delay(100);
}
'''


@check('an STM32Cube project: the example at the goal, and one with its encoder on two EXTI pins (the starter)')
def cube():
    import shutil
    from ratasim import paths, starter
    if not os.path.isdir(os.path.join(paths.EXTERNAL, 'ocelli', 'program')):
        print('     (left out: it takes the chip\'s headers from external/ocelli, which is not here)')
        return []
    out = []
    got, text = ratasim('starter', '--fw', 'cubemx', '--headless', '--echo', '--max-s', '30', '--maze', 'stairs',
                        '--expect', 'clean')
    if got or 'wall follower at 168 MHz, IMU 0x70' not in text:
        out.append(f'the example: exit {got}: {text[-400:]}')
    with tempfile.TemporaryDirectory() as d:
        shutil.copytree(os.path.join(os.path.dirname(starter.__file__), 'fw', 'cubemx'), d, dirs_exist_ok=True)
        os.remove(os.path.join(d, 'Core', 'Src', 'stm32f4xx_it.c'))
        with open(os.path.join(d, 'Core', 'Src', 'main.c'), 'w') as f:
            f.write(CUBE_MAIN)
        with open(os.path.join(d, 'wiring.h'), 'w') as f:
            f.write('motor(LEFT, pwm(TIM1, 1), pwm(TIM1, 2));\nmotor(RIGHT, pwm(TIM1, 3), pwm(TIM1, 4));\n'
                    'encoder(LEFT, PB0, PB1, 1440);\n')
        got, text = ratasim('starter', '--fw', d, '--headless', '--echo', '--max-s', '1')
        said = re.search(r'ticks (\d+) edges (\d+) left (\d+)', text)
        ticks, edges, left = map(int, said.groups()) if said else (0, 0, 0)
        if got or abs(ticks - 400) > 2 or not 300 < left <= edges < left + 20:
            out.append(f'its timer and its encoder: exit {got}: {text[-600:]}')
        os.remove(os.path.join(d, 'wiring.h'))
        got, text = ratasim('starter', '--fw', d, '--headless')
        if not got or 'it needs a wiring.h' not in text:
            out.append(f'without its wiring.h: exit {got}: {text[-300:]}')
    return out


@check('the example that solves the maze: searched, back at the start, raced, no touch (the starter)')
def solver():
    got, text = ratasim('starter', '--fw', 'solver', '--headless', '--echo', '--max-s', '20', '--maze', 'stairs',
                        '--expect', 'clean')
    out = [] if not got else [f'exit {got}: {text[-300:]}']
    times = re.findall(r'at the goal \(\d+, \d+\) in ([\d.]+) s', text)
    if len(times) != 2 or 'at the start (0, 0)' not in text:
        out.append(f'not its search and its first race at the goal: {text[-600:]}')
    got, text = ratasim('starter', '--fw', 'nobody', '--headless')
    if not got or 'cubemx, example, sketch, solver' not in text:
        out.append(f'--fw nobody: exit {got}: {text[-200:]}')
    return out


@check("ratasim plot: a run's trace, and robots' own logs beside it (the starter)")
def plot():
    from ratasim import plot as P
    out = []
    with tempfile.TemporaryDirectory() as d:
        got, text = ratasim('starter', '--headless', '--max-s', '6', '--maze', 'stairs', '--trace', 'run.npz', cwd=d)
        if got:
            return [f'no trace: {text[-300:]}']
        with open(os.path.join(d, 'a.txt'), 'w') as f:      # its parameters, then its table, in s, with no end
            f.write('kp = 0.5,\n#BEGIN LOG dt=0.001 n=3\nt,Vel,phase\n0.000,0.1,1\n0.001,0.2,1\n0.002,0.4,x\n#END LOG\n')
        with open(os.path.join(d, 'b.txt'), 'w') as f:      # another's, in ms
            f.write('t;Vel;Dist\n0.0;0.1;1\n0.5;0.2;2\n1.0;0.3;4\n')
        with contextlib.redirect_stdout(io.StringIO()):
            a, b, run = (P.load(os.path.join(d, f), ['speed_mm_s=Vel*1000']) for f in ('a.txt', 'b.txt', 'run.npz'))
        if list(a['t']) != [0, 1, 2] or list(b['t']) != [0, 0.5, 1] or a['cols'] != ['speed_mm_s', 'phase']:
            out.append(f"the logs read as {a['t']} {b['t']} {a['cols']}")
        if abs(a['rows'][2, 0] - 400) > 1e-9:
            out.append(f"--as Vel*1000: {a['rows'][:, 0]}")
        if not run['maze'] or [s[0].split(':')[0] for s in run['stretches']] != ['run 1', 'all of it']:
            out.append(f"its maze and its runs: {run['stretches']}")
        got, text = ratasim('plot', 'run.npz', 'a.txt', '--as', 'speed_mm_s=Vel*1000', '-o', 'x.html', cwd=d)
        with open(os.path.join(d, 'x.html')) as f:
            data = re.search(r'^const DATA = (.*);$', f.read(), re.M)
        if got or [f['name'] for f in json.loads(data[1])['files']] != ['run.npz', 'a.txt']:
            out.append(f'its page: exit {got}: {text[-300:]}')
        with open(os.path.join(d, 'none.txt'), 'w') as f:
            f.write('nothing here\n')
        for args in (['none.txt'], ['nofile'], ['a.txt', '--as', 'x=none'], ['run.npz'] * 4):
            got, text = ratasim('plot', *args, cwd=d)
            if not got or 'Traceback' in text:
                out.append(f'plot {" ".join(args)}: exit {got}: {text[-200:]}')
    return out


@check("ratasim fit: from a robot's own log (its time, its names, its units, a line cut short), its --set kept")
def fit_log():
    out = []
    with tempfile.TemporaryDirectory() as d:
        got, text = ratasim('bench', 'starter', 'step', '--ms', '300')
        lines = [line.split(',') for line in text.splitlines()]
        i = next((k for k, w in enumerate(lines) if w[0] == 't_ms'), len(lines))
        rows = [(-50, 0), *((float(w[0]), float(w[7])) for w in lines[i + 1:] if len(w) == 14)]
        log = os.path.join(d, 'real.txt')
        with open(log, 'w') as o:
            o.write('mybot 1.2\ntime_us;vL\n' + ''.join(
                f'{int(7e6 + (ms + 50) * 1000)};{x / 1000:.4f}\n' for ms, x in rows[::7]) + '99;')
        rms = []
        for volts in ('7.4', '3.7'):
            got, text = ratasim('fit', 'starter', 'step', log, '--as', 'speed_mm_s=vL*1000', '--from', '50', '--ms', '300',
                                '--params', 'MOTOR_R_OHM', '--evals', '2', '--set', f'BATTERY_V={volts}')
            m = re.search(r'rms ([\d.]+)$', text, re.M)
            rms.append(float(m[1]) if got == 0 and m else text[-200:])
        if not (isinstance(rms[0], float) and isinstance(rms[1], float) and rms[1] > 2 * rms[0]):
            out.append(f'a log of its own at 7.4 V and at 3.7: {rms}')
        got, text = ratasim('fit', 'starter', 'step', log + 'x', '--params', 'MOTOR_R_OHM')
        if got == 0 or 'Traceback' in text:
            out.append(f'no such log: {text[-200:]}')
    return out


@check("ratasim matrix and sweep: from another folder, its maze and its firmware there (the starter)")
def many():
    import csv
    import shutil
    from ratasim import maze, starter
    out = []
    with tempfile.TemporaryDirectory() as d:
        shutil.copytree(os.path.join(os.path.dirname(starter.__file__), 'fw', 'example'), os.path.join(d, 'fw'))
        shutil.copy(maze.maze_path('stairs'), os.path.join(d, 'mine.txt'))
        got, text = ratasim('matrix', 'm', '--robots', 'starter', '--mazes', 'mine.txt', '--fw', 'makers,fw',
                            '--args=--max-s 3', cwd=d)
        rows = list(csv.DictReader(open(os.path.join(d, 'm', 'summary.csv')))) if got == 0 else []
        if [(r['run'], r['error'], r['end_s']) for r in rows] != [('fw@fw', '', '3.0'), ('fw@makers', '', '3.0')]:
            out.append(f'matrix: exit {got}, {rows or text.strip().splitlines()[-1:]}')
        for name, goals in ('a', [(9, 20), (5, 30)]), ('b', [(8.04, 20)]):        # two runs' results: a race touched
            with open(os.path.join(d, 'm', f'starter__mine.txt__fw@{name}.json'), 'w') as f:
                json.dump({'runs': 2, 'at_goal': [{'time_s': t, 'at_s': at} for t, at in goals], 'simulated_s': 40,
                           'touches': [{'at_s': 26, 'geom': 'wall_v_1_1', 'pose': [9, 9, 0]}], 'end_pose': [9, 9, 0],
                           'firmware_stopped': None}, f)
            open(os.path.join(d, 'm', f'starter__mine.txt__fw@{name}.log'), 'w').close()
        got, text = ratasim('matrix', 'm', '--best', cwd=d)
        if [line.split()[1:] for line in text.splitlines() if line.startswith('mine.txt')] != [
                ['9.0', '8.0', '-', '-'], ['5.0*', '8.0', '-', '-']]:
            out.append(f'matrix --best: exit {got}, {text}')
        got, text = ratasim('sweep', 's', 'starter', '--vary', 'BATTERY_V=7,8', '--seeds', '2', '--maze', 'mine.txt',
                            '--max-s', '2', '--', '--fw', 'fw', cwd=d)
        rows = list(csv.DictReader(open(os.path.join(d, 's', 'sweep.csv')))) if got == 0 else []
        if [(r['BATTERY_V'], r['seed'], r['error']) for r in rows] != [
                ('7', '0', ''), ('7', '1', ''), ('8', '0', ''), ('8', '1', '')]:
            out.append(f'sweep: exit {got}, {rows or text.strip().splitlines()[-1:]}')
        for args in (['matrix', 'm', '--robots', 'nobody'], ['matrix', 'm', '--robots', 'starter', '--mazes', 'none'],
                     ['sweep', 's', 'starter', '--vary', 'NO_SUCH=1']):
            got, text = ratasim(*args, cwd=d)
            if got == 0 or 'Traceback' in text:
                out.append(f'{" ".join(args)}: exit {got}, {text.strip().splitlines()[-1:]}')
    return out


@check('ratasim matrix: a run that goes on from another is asked for with it, and waits for it')
def after():
    from ratasim import many, matrix
    runs = [('search', [], 1, True, ''), ('race', [], 1, True, 'search'), ('wall', [], 1, True, '')]
    out, ended = [], []
    for names, right in (('', 'search race wall'), ('race', 'search race'), ('wall', 'wall'), ('none', '')):
        if ' '.join(r[0] for r in matrix.wanted(runs, names)) != right:
            out.append(f'--runs {names!r}: not {right!r}')

    def run(name):
        time.sleep(0.1 if name == 'search' else 0)
        ended.append(name)
        return name, ''
    with contextlib.redirect_stdout(io.StringIO()):
        rows = many.each(run, ['search', 'race', 'wall'], 3, {'race': 'search'}.get)
    if rows != ['search', 'race', 'wall'] or ended != ['wall', 'search', 'race']:
        out.append(f'rows {rows}, ended {ended}')
    return out


@check("the window's and the videos' rays (--rays): from its sensors to what they see (the starter)")
def drawn_rays():
    import mujoco
    from ratasim.maze import Maze, maze_path
    from ratasim.recorder import SensorRays
    from ratasim.starter.robot import StarterRobot
    robot = StarterRobot(Maze.load(maze_path('oshwdem2026')))
    robot.put_down()
    rays = SensorRays(robot)
    got, out = rays.now(), []
    if [meets for *_, meets in got] != [False, True, True, False]:      # a straight ahead, a wall on each side
        out.append(f'meets a wall: {[meets for *_, meets in got]}')
    if not all(abs(b[0] - x) < 1e-6 for (_, b, _), x in zip(got[1:3], (0.006, 0.174))):
        out.append(f'its side rays end at {[b[0] for _, b, _ in got[1:3]]}')
    scene = mujoco.MjvScene(robot.model, maxgeom=5)
    rays.draw(scene, got)
    if scene.ngeom != 5:                # six to draw, room for five
        out.append(f'{scene.ngeom} drawn')
    robot.fw.close()
    return out


@check('the HAL: its serial port both ways, its battery, its fan (the starter)')
def hal():
    code = '''
import sys
from ratasim import overrides
overrides.apply("ratasim.starter", ["FAN_DOWNFORCE_N=2", "BATTERY_V=8.1"])
from ratasim.maze import Maze
from ratasim.starter.robot import StarterRobot
r = StarterRobot(Maze())
r.put_down()
def load():     # what the floor holds up, N
    return sum(r.data.efc_force[c.efc_address] for c in r.data.contact[:r.data.ncon])
for _ in range(300): r.step()
assert r.fw.received() == "8100 mV", "its battery"
was = load()
r.send("f 1000")
for _ in range(300): r.step()
assert r.fw.received() == "(f 1000)", "what it was sent"
assert abs(load() - was - 2.0) < 0.1, f"its fan: {load() - was:.2f} N, not 2"
'''
    with tempfile.TemporaryDirectory() as d:
        with open(os.path.join(d, 'main.c'), 'w') as f:
            f.write('#include <stdio.h>\n#include "hal.h"\nint main(void) {\n  hal_printf("%d mV", hal_battery_mv());\n  for (;;) {\n'
                    '    int c = getchar();\n    if (c == 102) hal_printf("("), hal_fan(1000);\n'
                    '    if (c >= 0) hal_printf(c == 10 ? ")" : "%c", c);\n    hal_delay_ms(1);\n  }\n}\n')
        r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True,
                           env=dict(os.environ, PYTHONPATH=os.path.dirname(HERE), STARTER_FW_DIR=d))
    return [(r.stderr.strip().splitlines() or ['?'])[-1]] if r.returncode else []


@check('ratasim new: a robot of its own in another folder, its numbers changed, a sensor more (the starter)')
def new():
    out = []
    with tempfile.TemporaryDirectory() as d:
        bot = os.path.join(d, 'quickbot')
        got, text = ratasim('new', 'quickbot', cwd=d)
        if got:
            return [f'not made: {text[-300:]}']
        left = [os.path.join(w, f) for w, _, files in os.walk(bot) for f in files if f.endswith('.py')
                and re.search(r'^\s*from \.\.|\bratasim[ ./]starter\b', open(os.path.join(w, f)).read(), re.M)]
        out += [f"{f}: still the starter's" for f in left]
        for name, was, now in (('config.py', 'WHEEL_RADIUS_MM = 15.0', 'WHEEL_RADIUS_MM = 14.0'),
                               ('config.py', "'FR': (", "'MID': ((0.0, 40.0, 4.0), 90.0), 'FR': ("),
                               ('fw/hal.h', 'HAL_FR = 3,', 'HAL_MID = 3, HAL_FR = 4,')):
            path = os.path.join(bot, name)
            text = open(path).read()
            if text.count(was) != 1:
                out.append(f'{name}: no {was!r}')
            with open(path, 'w') as f:
                f.write(text.replace(was, now))
        got, text = ratasim('./quickbot', '--headless', '--max-s', '3', '--trace', 't.npz', '--expect', 'no-touch', cwd=d)
        if got or 'run 1 started' not in text:
            out.append(f'its run: exit {got}: {text[-300:]}')
        got, text = ratasim('trace', 't.npz', cwd=d)
        if 'ir_MID' not in text:
            out.append(f'no fifth sensor in its trace: {text[:200]}')
        for args in (['starter'], ['json'], ['quickbot'], ['a-b'], ['x', '--from', 'nobody']):
            got, text = ratasim('new', *args, cwd=d)
            if got != 2 or 'error:' not in text:
                out.append(f'new {" ".join(args)}: exit {got}: {text[-200:]}')
    return out


@check("a robot's own submodules are all it needs")
def own():
    """Each robot's modules read, on import, nothing of a submodule it does not declare: whoever downloads only its
    own (or none: the starter's) could not run it. A process for each, so that one's modules do not hide another's."""
    from ratasim import paths, registry
    code = '''
import importlib, importlib.util, os, sys
external, slug, allowed = sys.argv[1], sys.argv[2], sys.argv[3:]
def hook(event, args):
    if event in ("open", "os.listdir") and isinstance(args[0], str):
        path = os.path.abspath(args[0])
        if path.startswith(external + os.sep):
            top = "external/" + path[len(external) + 1:].split(os.sep)[0]
            if top not in allowed:
                raise SystemExit(f"{slug}: reads {path[len(external) - 8:]}, in a submodule not in its needs")
sys.addaudithook(hook)
for name in ("config", "model", "robot", "run"):
    module = f"ratasim.{slug}.{name}"
    if importlib.util.find_spec(module):
        importlib.import_module(module)
'''
    env = {**os.environ, 'PYTHONPATH': paths.REPO}
    procs = {slug: subprocess.Popen([sys.executable, '-c', code, paths.EXTERNAL, slug, *r.needs], env=env,
                                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
             for slug, r in registry.robots().items() if r.module.startswith('ratasim.') and here(r)}
    errors = {slug: p.communicate()[1] for slug, p in procs.items()}
    return [errors[slug].strip().splitlines()[-1] for slug, p in procs.items() if p.returncode]


@check('a submodule that is not here, or another folder in its place: said before anything runs')
def submodules():
    from ratasim import firmware, modes, paths, registry
    out, was, here_ = [], paths.REPO, dict(os.environ)
    with tempfile.TemporaryDirectory() as tmp:
        fork = os.path.join(tmp, 'fork')
        for d in ('external/ZoroBot3/source_code', 'fork/src/mmlib', 'fork/src/printf', 'fork/docs'):
            os.makedirs(os.path.join(tmp, d))
        try:
            paths.REPO = tmp
            for slug, wanted in (('starter', None), ('zorobot', None), ('kerise', 'update --init external/kerise-v1'),
                                 ('bulebule', '--init external/bulebule && git -C external/bulebule submodule update '
                                              '--init src/mmlib src/printf')):
                got = paths.require(slug, ask=False)
                if bool(got) != bool(wanted) or wanted and not got.endswith(wanted):
                    out.append(f'{slug}: {got}')
            got = paths.require('bulebule', ask=False, fw=fork)
            if not got or not got.endswith(f'git -C {fork} submodule update --init src/mmlib src/printf'):
                out.append(f'a fork without its submodules: {got}')
            zorobot = registry.get('zorobot')
            firmware.find(zorobot, os.path.join(tmp, 'external/ZoroBot3'))
            try:
                firmware.find(zorobot, os.path.join(tmp, 'external/ZoroBot3/source_code'))
                out.append('a folder inside a clone taken as the clone')
            except SystemExit as e:
                if not str(e).endswith(f'--fw {tmp}/external/ZoroBot3?'):
                    out.append(str(e))
        finally:
            paths.REPO = was
    if dict(os.environ) != here_ or not modes.text('zorobot'):
        out.append('the environment changed')
    return out


@check('firmware builds: another source folder or another Makefile, a full build')
def builds():
    from ratasim.fwlib import make
    out = []
    with tempfile.TemporaryDirectory() as d:
        fw = os.path.join(d, 'fw')
        os.makedirs(fw)
        with open(os.path.join(fw, 'Makefile'), 'w') as f:
            f.write('$(OUT): src.c\n\t@echo built >> $(LOG); touch $@\n')
        open(os.path.join(fw, 'src.c'), 'w').close()
        log, lib = os.path.join(d, 'log'), os.path.join(d, 'build', 'lib.so')
        # built, up to date, another folder: built again, up to date, another Makefile: built again, up to date
        for src in ('a', 'a', 'b', 'b', 'b*', 'b'):
            if src == 'b*':
                src = 'b'
                with open(os.path.join(fw, 'Makefile'), 'a') as f:
                    f.write('# other flags\n')
            copy = make(fw, lib, f'X_DIR={src}', f'OUT={lib}', f'LOG={log}')
            if copy == lib or not os.path.exists(copy):
                out.append(f'{copy}: not a copy of its own')
        built = sum(1 for _ in open(log))
        if built != 3:
            out.append(f'built {built} times, not 3 (the first time, and when its folder and its Makefile changed)')
    return out


if __name__ == '__main__':
    if LEFT_OUT:
        print(f'left out, for want of {" ".join(sorted(LEFT_OUT))}: git submodule update --init')
    print(f'{len(FAILS)} problem(s)' if FAILS else 'all quick checks pass')
    sys.exit(1 if FAILS else 0)
