"""A robot's run in the simulator, what every robot's runner (ratasim/ROBOT/run.py) shares: its options, its view
(window, video, trace), its stopwatch, its loop, its touches, what its firmware prints (its log, --echo), its end, and
its console (--console).

    p = parser('ratasim ROBOT', __doc__)            # --maze
    p.add_argument(...)                             # its own options: its modes
    add_common_args(p, max_s=300)                   # its view's, --max-s, --seed, --log, --echo, --console, --port
    a = p.parse_args(argv)
    run = MyRun(MyRobot(...), a, 'its title')       # a Runner, its hooks (watch, heard, ...) its own
    run.start(steps)                                # its makers' start (ratasim/start.py)
    run.until(lambda: over)                         # until then, --max-s, or :quit
    run.end()

Its console (--console): every line typed (stdin), or written to its serial port (--port: a pseudo-terminal, which a
terminal program opens as the robot's port), goes to its firmware as over its serial port or Bluetooth
(robot.send), except the simulator's own:
    :press [BUTTON]     a button pressed                :cover S [S ...]   a hand in front of these sensors
    :lift               held up                         :put-down [X Y [DEG]]   put down in a cell (its start cell)
    :wait MS            the next lines MS later (scripts)   :reset   a power cycle, put down in its start cell
    :quit                                               (a robot that can be: robot.boot)
What its firmware prints goes to its serial port too, and is printed (--echo). Its makers' start is played first;
then it runs until --max-s (with a window: until it is closed) or :quit.
"""
import argparse
import os
import queue
import sys
import threading
import time

from .recorder import WindowClosed, add_view_args, make_view, time_limit
from .start import play
from .stopwatch import Stopwatch


def parser(prog, doc):
    """Its options' parser, with --maze."""
    p = argparse.ArgumentParser(prog=prog, description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--maze', default='oshwdem2026')
    return p


def add_common_args(p, max_s, seed=True, what='its firmware'):
    """Every runner's options after its own: its view's (ratasim/recorder.py), --max-s (max_s its default), --seed
    (its noise; not for a robot with none), --log, --echo (what prints: what), --console and --port."""
    add_view_args(p)
    p.add_argument('--max-s', type=float,
                   help=f'stop after these simulated seconds (default {max_s:g}; with a window, none)')
    if seed:
        p.add_argument('--seed', type=int, default=0)
    p.add_argument('--log', help=f'write everything {what} prints here')
    p.add_argument('--echo', action='store_true', help=f'print what {what} prints')
    p.add_argument('--console', action='store_true',
                   help='after its start, lines typed (stdin) go to its serial port (:press, :cover, :lift, '
                        ':put-down, :wait, :quit: the simulator\'s)')
    p.add_argument('--port', metavar='PATH', help='with --console: its serial port also as a pseudo-terminal linked '
                   'here, for a terminal program')
    add_result_args(p)


class Runner:
    """One robot's run. Its hooks, for a runner's subclass: watch() every ms (False: stop), heard(line) each whole
    line its firmware prints, fast(fast) whether its video goes at 8x, halted() what is printed if its firmware
    stops."""
    HALTED = 'firmware halted'
    LOG_LINES = True        # its log: each line with its time; False: as its firmware prints it
    ECHO = '  | '           # --echo: before each line

    def __init__(self, robot, a, title, led=None, max_s=300):
        self.r, self.a = robot, a
        self.clock = Stopwatch(robot.maze)
        self.rec = make_view(robot, a, title, led=led, clock=self.clock)
        a.max_s = time_limit(a, self.rec, max_s)
        self.log = open(a.log, 'w', buffering=1) if a.log else None
        self.t0 = time.monotonic()
        self.crash_t = -10000
        self.partial = ''
        self.console = Console(self, a.port) if a.console else None
        self.echo = a.echo or a.console
        self.quit = self.interrupted = False
        self.title = title
        for problem in robot.maze.problems():
            print(f'warning: the maze: {problem}')
        self.touches = []           # (simulated ms, geom, pose)
        if self.rec:
            self.rec.touches = self.touches
        self.stopped = None         # what was printed when its firmware stopped

    # ---- hooks --------------------------------------------------------------------------------------------------
    def watch(self):
        return True

    def heard(self, line):
        pass

    def fast(self, fast):
        return fast

    def halted(self):
        """What stopped its firmware: a reset, a crash or a loop that never waits (and where: FirmwareLib.why), or
        the end of its main()."""
        fw = self.r.fw
        state = getattr(fw, 'state', None)
        why = fw.why() if hasattr(fw, 'why') else ''
        if why:
            return f'firmware {"hung" if state == 4 else "fault"}: {why}'
        return 'firmware reset' if state == 1 else self.HALTED + (': its main() ended' if state == 2 else '')

    # ---- what it says, and its firmware --------------------------------------------------------------------------
    def now(self):
        return self.r.fw.time_ms() / 1000

    def stamp(self):
        return f'[{self.now():7.2f}]'

    def say(self, text):
        print(f'{self.stamp()} {text}')
        if self.rec:
            self.rec.status = text
            if hasattr(self.rec, 'say'):
                self.rec.say(text)

    def output(self, out):
        """What its firmware printed: to its log, its console's port, echoed and heard() line by line (whole lines:
        its output comes in pieces)."""
        if self.log and not self.LOG_LINES:
            self.log.write(out)
        if self.console:
            self.console.write(out)
        *lines, self.partial = (self.partial + out).split('\n')
        for line in lines:
            self.one_line(line.rstrip('\r'))

    def rest(self):
        """The last it printed, a line with no end too."""
        out = self.r.fw.received()
        if out:
            self.output(out)
        if self.partial:
            self.one_line(self.partial)
            self.partial = ''

    def one_line(self, line):
        """A whole line it printed."""
        if self.log and self.LOG_LINES:
            self.log.write(f'[{self.now():8.3f}] {line}\n')
        if self.echo:
            self.echo_line(line)
        if self.rec and hasattr(self.rec, 'heard'):
            self.rec.heard(line)
        self.heard(line)

    def echo_line(self, line):
        print(f'{self.ECHO}{line}')

    # ---- its run -----------------------------------------------------------------------------------------------
    def run(self, ms, fast=False):
        """ms of its run: False if its firmware stopped, a hook stopped it, or --max-s came before; or if its user ended
        it: :quit, the window closed, Ctrl-C (its end, its trace, its video and its --json as at any other end)."""
        if self.stopped or self.quit:
            return False
        try:
            return self._run(ms, fast)
        except WindowClosed:
            print(f'{self.stamp()} its window closed')
        except KeyboardInterrupt:
            print(f'\n{self.stamp()} ended here (Ctrl-C)')
            self.interrupted = True
        self.quit = True
        return False

    def _run(self, ms, fast):
        r = self.r
        end, last = r.fw.time_ms() + ms, self.a.max_s * 1000
        while r.fw.time_ms() < end:
            if r.fw.time_ms() >= last:
                return False
            if self.console and self.console.live:
                self.console.poll()
                if self.quit:
                    return False
            if r.step():
                self.rest()                 # what it printed before it stopped
                self.stopped = self.halted()
                print(f'{self.stamp()} {self.stopped}')
                return False
            self.clock.update(r.fw.time_ms(), r.pose())
            out = r.fw.received()
            if out:
                self.output(out)
            if self.watch() is False:
                return False
            hit = r.crashed()
            if hit and r.fw.time_ms() - self.crash_t > 1000:
                self.crash_t = r.fw.time_ms()
                print(f'{self.stamp()} touches {hit} at {[round(v) for v in r.pose()]}')
                self.touches.append((r.fw.time_ms(), hit, [round(v) for v in r.pose()]))
            if self.rec:
                self.rec.maybe_frame(fast=self.fast(fast))
        return True

    def start(self, steps):
        """Its makers' start (ratasim/start.py), its waits at 8x on video."""
        play(self.r, steps, lambda ms: self.run(ms, fast=True), self.say)
        if self.console:
            self.console.live = True        # its lines once it has been started

    def until(self, over=lambda: False, ms=500):
        """Its run in slices of ms (100 with a console) until over(), --max-s, or it stops; with a console, until
        --max-s or :quit."""
        while self.r.fw.time_ms() < self.a.max_s * 1000 and (self.console or not over()):
            if not self.run(100 if self.console else ms):
                return False
        return True

    def end(self, extra=''):
        """Its end line (tests/robots.py, matrix and reference read it), and all closed. Exits 1 if it did not do what
        --expect asks, or its firmware crashed or hung."""
        self.rest()
        if self.now() >= self.a.max_s and not self.stopped:
            print(f'{self.stamp()} its time is up (--max-s {self.a.max_s:g}: a longer run)')
        print(f'end: {self.now():.1f} s simulated in {time.monotonic() - self.t0:.0f} s, '
              f'pose {[round(v) for v in self.r.pose()]}{extra}')
        if getattr(self.a, 'json', None):
            self.write_json(self.a.json)
        if self.rec:
            self.rec.close()
        if self.log:
            self.log.close()
        if self.console:
            self.console.close()
        self.r.fw.close()
        failed = self.unmet()
        if failed:
            print(f'expected: {failed}')
        if failed or (self.stopped and self.stopped.startswith(('firmware fault', 'firmware hung'))):
            sys.exit(1)
        if self.interrupted:
            sys.exit(130)

    def unmet(self):
        """What of --expect it did not do ('' if all, or none expected)."""
        return unmet(getattr(self.a, 'expect', None), self.clock, self.touches, self.stopped)

    def result(self):
        """Its run as data (--json)."""
        return result(self.title, self.a, self.now(), time.monotonic() - self.t0, self.clock, self.touches,
                      self.r.pose(), self.stopped)

    def write_json(self, path):
        write_json(path, self.result())


def unmet(expect, clock, touches, stopped):
    """What of --expect (goal, no-touch, clean) a run did not do: '' if all, or none expected."""
    out = []
    if expect in ('goal', 'clean') and not clock.goals:
        out.append('the goal, not reached')
    if expect in ('no-touch', 'clean') and touches:
        out.append(f'no touch, {len(touches)} touch(es)')
    if expect == 'clean' and stopped:
        out.append(f'its firmware running, it stopped ({stopped})')
    return '; '.join(out)


def result(title, a, simulated_s, wall_s, clock, touches, pose, stopped):
    """A run as data (--json): times in seconds, poses as (x mm, y mm, heading deg); touches (ms, geom, pose)."""
    from . import firmware, overrides
    return {
        'robot': title,
        'maze': getattr(a, 'maze', None),
        'seed': getattr(a, 'seed', None),
        'simulated_s': round(simulated_s, 3),
        'wall_s': round(wall_s, 1),
        'goal': sorted(clock.goal),
        'runs': clock.runs,
        'at_goal': [{'run': n, 'time_s': ms / 1000, 'at_s': t / 1000} for n, ms, t in clock.goals],
        'touches': [{'at_s': t / 1000, 'geom': g, 'pose': p} for t, g, p in touches],
        'end_pose': [round(v, 1) for v in pose],
        'firmware_stopped': stopped,
        'firmware': firmware.USED,        # None: its makers'
        'set': {k: v if isinstance(v, (int, float, str, bool)) else repr(v) for k, v in overrides.APPLIED.items()},
    }


def write_json(path, data):
    import json
    with open(path, 'w') as f:
        json.dump(data, f)
        f.write('\n')


def add_result_args(p):
    """--expect and --json (every runner's, add_common_args; Ratatron's own)."""
    p.add_argument('--expect', choices=('goal', 'no-touch', 'clean'),
                   help='exit 1 unless it reached the goal (goal), touched no wall (no-touch), or both and its '
                        'firmware never stopped (clean): for scripts and CI')
    p.add_argument('--json', metavar='OUT.json', help='its result here at its end: its runs at the goal, its touches, '
                   'where it ended, whether its firmware stopped (for scripts)')


class Console:
    """--console: lines from stdin, and from its serial port's pseudo-terminal (--port), to its firmware; what it
    prints to the port. Lines are taken between its milliseconds, in order."""

    def __init__(self, runner, port=None):
        self.runner = runner
        self.inbox = queue.Queue()
        self.fd = self.link = None
        self.hold_ms = 0        # :wait: no line before this time
        self.live = False       # its lines taken: after its makers' start
        threading.Thread(target=self._read, args=(sys.stdin,), daemon=True).start()
        if port:
            self.link = port
            self.fd = open_port(port, self.inbox)
            print(f'its serial port: {os.path.relpath(port)}')
        print("its console: lines to its firmware; :press, :cover, :lift, :put-down, :wait, :quit the simulator's")

    def _read(self, f):
        for line in f:
            self.inbox.put(line.rstrip('\r\n'))
        self.inbox.put(':eof')

    def poll(self):
        while self.runner.r.fw.time_ms() >= self.hold_ms and not self.inbox.empty():
            self.handle(self.inbox.get())

    def handle(self, line):
        r = self.runner.r
        if not line.startswith(':'):
            try:
                r.send(line)
            except (AttributeError, ValueError) as e:
                print(f'?? {e if isinstance(e, ValueError) else "its firmware reads nothing from a serial port"}')
            return
        words = line[1:].split()
        cmd, args = (words[0].lower(), words[1:]) if words else ('', [])
        try:
            if cmd == 'press':
                r.press(*(int(v) if v.isdigit() else v for v in args[:1]))
            elif cmd == 'cover' and args:
                r.cover(args)
            elif cmd == 'lift':
                r.lift()
            elif cmd == 'put-down':
                cell = (int(args[0]), int(args[1])) if len(args) >= 2 else (0, 0)
                r.put_down(cell, float(args[2]) if len(args) > 2 else 0.0)
                self.runner.clock.moved()
            elif cmd == 'reset':
                if not hasattr(r, 'boot'):
                    raise ValueError('it has no power cycle in the simulator (robot.boot)')
                r.put_down()
                self.runner.clock.moved()
                r.boot('power-on')
            elif cmd == 'wait' and args:
                self.hold_ms = self.runner.r.fw.time_ms() + int(args[0])
            elif cmd == 'quit':
                self.runner.quit = True
            elif cmd != 'eof':
                print(f'?? {line}')
        except (AttributeError, ValueError, TypeError) as e:
            print(f'?? {line}: {e}')

    def write(self, text):
        if self.fd is not None:
            try:        # non-blocking: with nothing reading, what does not fit is lost (as over a serial port)
                os.write(self.fd, text.replace('\r\n', '\n').replace('\n', '\r\n').encode())
            except OSError:
                pass

    def close(self):
        if self.link:
            try:
                os.remove(self.link)
            except OSError:
                pass


def open_port(path, inbox):
    """A serial port as a pseudo-terminal linked at path: what a program writes to it comes to inbox line by line;
    returns its master (written to). Its slave stays open here, so the port outlives the programs that open it;
    non-blocking: with none, what is written is lost, not the run."""
    import pty
    import select
    import tty
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    try:
        os.remove(path)
    except OSError:
        pass
    os.symlink(os.ttyname(slave), path)

    def read():
        buf = b''
        while True:
            select.select([master], [], [], 0.1)
            try:
                chunk = os.read(master, 256)
            except OSError:         # nothing yet, or no program on the other end
                time.sleep(0.05)
                continue
            buf += chunk
            while b'\n' in buf or b'\r' in buf:
                line, buf = buf.replace(b'\r\n', b'\n').replace(b'\r', b'\n').split(b'\n', 1)
                inbox.put(line.decode(errors='replace'))
    threading.Thread(target=read, daemon=True).start()
    open_port.slave = slave         # kept open
    return master
