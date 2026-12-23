"""What shows a robot running its firmware in a maze, every robot's: a video (Recorder), MuJoCo's window (Viewer),
both at once (Both). Both with the HUD beside the run by default (ratasim/hud.py: the robot, its run and stopwatch, the
maze with its trail, its firmware's console); --no-hud: as before it."""
import math
import os
import subprocess
import sys
import threading
import time

import mujoco


class WindowClosed(SystemExit):
    """The window's user closed it: the run ends there (ratasim/runner.py)."""


class SensorRays:
    """Its distance sensors' axes drawn from each to what it sees (--rays, the window's s key): green to a wall, dim if
    it reaches none within FAR_MM."""
    FAR_MM = 400.0

    def __init__(self, robot):
        from .ir import Hits
        self.r = robot
        self.hits = Hits(robot.model, robot.data, robot.body, math.inf)

    def now(self):
        """[(from, to (m, in the world), whether it meets a wall)]"""
        out = []
        for name in self.r.IR_SENSORS:
            origin, way = self.r.sensor_ray(name)
            mm = self.hits(origin, way)[0]
            out.append((origin, origin + way * min(mm, self.FAR_MM) / 1000, mm < self.FAR_MM))
        return out

    @staticmethod
    def draw(scene, rays):
        """Added to a scene that is to be drawn (a renderer's, updated)."""
        import numpy as np
        for a, b, meets in rays:
            green = np.array([0.35, 1.0, 0.3, 0.9 if meets else 0.25], np.float32)
            for kind in ('LINE', 'SPHERE') if meets else ('LINE',):
                if scene.ngeom >= scene.maxgeom:
                    return
                g = scene.geoms[scene.ngeom]
                mujoco.mjv_initGeom(g, getattr(mujoco.mjtGeom, 'mjGEOM_' + kind), np.full(3, 0.003), b,
                                    np.eye(3).ravel(), green)
                if kind == 'LINE':
                    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0008, a, b)
                g.emission = 1.0
                scene.ngeom += 1


class Recorder:
    """An mp4 (ffmpeg): a camera following the robot, the whole maze in a corner with its trail, the time, a status
    line, its LEDs and the stopwatch (.clock). The robot: .model, .data, .maze, .pose() (mm, deg) and .fw.time_ms().
    led: its LED's colour now (r, g, b from 0 to 1), or a list of them (a row of LEDs, as Ratatron's six).
    A reset (a new boot: its firmware's clock from 0 again) goes on recording from there.
    camera 'fixed': the whole maze from above its south side, still, up to 1920x1080 (no corner view).
    hud: the HUD's column on its right (ratasim/hud.py), up to 1920x1080, in place of the corner view and the title.
    rays: its sensors' (SensorRays)."""

    def __init__(self, robot, path, title, width=1280, height=720, fps=30, speed=1.0, led=None, camera='follow',
                 hud=True, rays=False):
        self.rays = SensorRays(robot) if rays else None
        self.r, self.fps, self.speed, self.fixed = robot, fps, speed, camera == 'fixed'
        if self.fixed or hud:      # as large as its model's offscreen buffer allows
            width = min(1920, robot.model.vis.global_.offwidth)
            height = min(width * 9 // 16, robot.model.vis.global_.offheight)
        self.hud = None
        view_w = width
        if hud:
            from .hud import Hud
            self.hud = Hud(robot, title, led)
            view_w = width - self.hud.column(height).shape[1]
        m = robot.model
        self.big = mujoco.Renderer(m, height, view_w)
        self.small = mujoco.Renderer(m, 300, 300)
        self.cam, self.top = mujoco.MjvCamera(), mujoco.MjvCamera()
        side = robot.maze.size * 0.18
        self.top.lookat[:] = (side / 2, side / 2, 0)
        self.top.distance, self.top.elevation, self.top.azimuth = side * 1.75, -90, 90
        self.cam.distance, self.cam.elevation, self.cam.azimuth = 0.55, -45, 90
        if self.fixed:
            self.cam.lookat[:] = (side / 2, side / 2 - side * 0.12, 0)
            self.cam.distance, self.cam.elevation, self.cam.azimuth = side * 1.3, -60, 90
        self.next_ms = self.last_t = robot.fw.time_ms()
        self.w, self.h = width, height
        self.trail = []
        self.status = ''
        self.clock = None           # a Stopwatch, drawn under the title
        self.title, self.led = title, led
        self.path = path
        try:        # in a session of its own: a Ctrl-C ends the run, and the run its video
            self.ff = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                                        '-s', f'{width}x{height}', '-r', str(fps), '-i', '-', '-c:v', 'libx264',
                                        '-pix_fmt', 'yuv420p', '-crf', '22', path], stdin=subprocess.PIPE,
                                       start_new_session=True)
        except FileNotFoundError:
            raise SystemExit("ratasim: --record needs ffmpeg, which was not found (sudo apt install ffmpeg)")

    def _write(self, frame):
        try:
            self.ff.stdin.write(frame)
        except BrokenPipeError:
            raise SystemExit(f'ratasim: ffmpeg could not make {self.path} (its error is above)')

    def maybe_frame(self, fast=False):
        from PIL import Image
        r = self.r
        t = r.fw.time_ms()
        if t < self.last_t:         # its clock went back: a reset
            self.next_ms = t
        self.last_t = t
        if t < self.next_ms:
            return
        speed = 8.0 if fast else self.speed
        self.next_ms = t + max(1, int(1000 * speed / self.fps))
        x, y, yaw = r.pose()
        if not self.fixed:
            look, target = self.cam.lookat, (x / 1000, y / 1000, 0.0)
            for i in range(3):
                look[i] = 0.8 * look[i] + 0.2 * target[i] if look.any() else target[i]
        self.big.update_scene(r.data, self.cam)
        if self.rays:
            self.rays.draw(self.big.scene, self.rays.now())
        if self.hud:
            import numpy as np
            self.hud.status, self.hud.clock, self.hud.speed = self.status, self.clock, speed
            frame = np.concatenate([self.big.render(), self.hud.column(self.h)], axis=1)
            self._write(np.ascontiguousarray(frame).tobytes())
            return
        frame = Image.fromarray(self.big.render())
        self.trail.append((x, y))
        if not self.fixed:
            self._inset(frame, x, y)
        self._overlay(frame, t, speed)

    def _inset(self, frame, x, y):
        from PIL import Image, ImageDraw
        r = self.r
        self.small.update_scene(r.data, self.top)
        inset = Image.fromarray(self.small.render())
        d2 = ImageDraw.Draw(inset)
        side = r.maze.size * 180.0
        k = 300 / (2 * 1.75 * side * math.tan(math.radians(self.r.model.vis.global_.fovy / 2)))   # px per mm
        pts = [(150 + (px - side / 2) * k, 150 - (py - side / 2) * k) for px, py in self.trail[-4000:]]
        if len(pts) > 1:
            d2.line(pts, fill=(80, 200, 255), width=2)
        frame.paste(inset, (self.w - 310, 10))

    def _overlay(self, frame, t, speed):
        from PIL import ImageDraw
        d = ImageDraw.Draw(frame)
        d.rectangle((0, 0, 420, 64), fill=(0, 0, 0))
        d.text((10, 8), f'{self.title} - its firmware, simulated    t = {t / 1000:6.1f} s   x{speed:g}', fill=(255, 255, 255))
        d.text((10, 34), self.status, fill=(255, 220, 60))
        if self.led:
            leds = self.led()
            leds = leds if isinstance(leds, list) else [leds]
            size = 18 if len(leds) == 1 else 12
            for i, c in enumerate(reversed(leds)):     # right-aligned on the status line
                x1 = 410 - i * (size + 4)
                d.ellipse((x1 - size, 52 - size, x1, 52), fill=tuple(int(255 * v) for v in c), outline=(120, 120, 120))
        if self.clock:
            self.clock.draw(d, 0, 64)
        self._write(frame.tobytes())

    def heard(self, line):
        if self.hud:
            self.hud.heard(line)

    def say(self, text):
        if self.hud:
            self.hud.say(text)

    def close(self):
        try:
            self.ff.stdin.close()
        except BrokenPipeError:
            pass
        self.ff.wait()


class Paced:
    """A window's pace: the run kept to the wall clock at .speed (the waits between runs at 8x; speed 0: as fast as
    it goes; .speed can change on the way)."""

    def _pace_init(self, speed):
        self.speed = speed
        self.wall0, self.sim0, self.rate = time.monotonic(), self.r.fw.time_ms(), speed

    def _again(self):
        """Its pace kept from now on: not catching up with a wait."""
        self.wall0, self.sim0 = time.monotonic(), self.r.fw.time_ms()

    def _pace(self, fast, now, t):
        """The rate now; sleeps what the run is ahead of the clock."""
        rate = 8.0 if fast else self.speed
        if rate != self.rate or t < self.sim0:      # re-anchor the clock when the pace changes, or after a reset
            self.wall0, self.sim0, self.rate = now, t, rate
        if rate > 0:
            ahead = (t - self.sim0) / 1000.0 / rate - (now - self.wall0)
            if ahead > 0.002:
                time.sleep(min(ahead, 0.05))
            elif ahead < -0.5:                      # slower than asked: do not try to catch up
                self.wall0, self.sim0 = now, t
        return rate


class Viewer(Paced):
    """MuJoCo's window on the run (--no-hud), paced to the clock. Same calls as Recorder. key_callback: its keys
    (MuJoCo's keycodes); follow: its camera on the robot. No text on it: in MuJoCo 4.0.1 its passive window's
    set_texts and set_images wait for good (from the thread that syncs it) or a second each (from another)."""

    def __init__(self, robot, speed=1.0, key_callback=None, follow=False):
        import mujoco.viewer
        self.r, self.status, self.clock, self.follow = robot, '', None, follow
        before = set(threading.enumerate())
        self.v = mujoco.viewer.launch_passive(robot.model, robot.data, key_callback=key_callback)
        self.threads = [t for t in threading.enumerate() if t not in before]     # its window's
        side = robot.maze.size * 0.18
        self.v.cam.lookat[:] = (side / 2, side / 2, 0)
        self.v.cam.distance, self.v.cam.elevation, self.v.cam.azimuth = side * 1.25, -70, 90
        self.last = 0.0
        self._pace_init(speed)

    def maybe_frame(self, fast=False):
        if not self.v.is_running():
            raise WindowClosed('window closed')
        now, t = time.monotonic(), self.r.fw.time_ms()
        if now - self.last > 1 / 60:
            if self.follow:
                x, y, _ = self.r.pose()
                self.v.cam.lookat[:] = (x / 1000, y / 1000, 0)
            self.v.sync()
            self.last = now
        self._pace(fast, now, t)

    def heard(self, line):
        pass

    def say(self, text):
        pass

    def close(self):
        self.v.close()
        for t in self.threads:      # let its window finish: at the interpreter's exit it would crash in glfw
            t.join(3)


# Tk's keys as MuJoCo's (GLFW's) keycodes, for a key_callback
TK_KEYS = {'Prior': 266, 'Next': 267, 'End': 269, 'Home': 268, 'Up': 265, 'Down': 264, 'Left': 263, 'Right': 262, 'space': 32,
           'Return': 257, 'Escape': 256, 'BackSpace': 259, 'Tab': 258}


class Window(Paced):
    """The run in a window of its own with the HUD on its right (ratasim/hud.py), paced to the clock. Its 3D view is
    drawn offscreen (as the video's) by a thread of its own, from a copy of the robot's state, 30 times a second at
    most: the run goes on meanwhile. Its camera: drag to turn it, right-drag (or shift-drag) to move it, the wheel to
    zoom. Its keys: KEYS. Same calls as Recorder; key_callback and follow as Viewer's."""

    FPS, HUD_HZ = 30, 15
    PACES = (0.02, 0.05, 0.1, 0.25, 0.5, 1, 2, 4, 8, 0)     # 0: as fast as it goes
    KEYS = "space stops it and goes on, . a ms more, + and - its pace, t stops it at its next touch, s its sensors' rays, " \
           'f follows it'

    def __init__(self, robot, speed=1.0, key_callback=None, follow=False, title='', led=None, rays=False):
        import queue
        import tkinter as tk
        from .hud import Hud
        self.r, self.status, self.clock, self.follow, self.keys = robot, '', None, follow, key_callback
        self.hud = Hud(robot, title, led)
        self.rays, self.rays_on = SensorRays(robot), rays
        self.touches = ()
        self.paused, self.more, self.at_touch, self.touched = False, 0, False, 0
        self.root = tk.Tk()
        self.root.title(f'ratasim · {self.hud.name}')
        self.root.configure(bg='#04040a')
        off = robot.model.vis.global_
        self.h = min(off.offheight, 900, int(self.root.winfo_screenheight() * 0.8))
        self.w = int(self.h * 16 / 9)
        self.root.geometry(f'{self.w}x{self.h}')
        self.label = tk.Label(self.root, bd=0, bg='#04040a')
        self.label.pack(fill='both', expand=True)
        self.root.protocol('WM_DELETE_WINDOW', self._closed)
        self.closed = False
        m = robot.model
        self.cam = mujoco.MjvCamera()
        side = robot.maze.size * 0.18
        self.cam.lookat[:] = (side / 2, side / 2, 0)
        self.cam.distance, self.cam.elevation, self.cam.azimuth = side * 1.25, -70, 90
        self.scene = mujoco.MjvScene(m, maxgeom=100)        # for mjv_moveCamera only
        self.drag = None
        self.label.bind('<ButtonPress>', self._press)
        self.label.bind('<B1-Motion>', lambda e: self._move(e, 1))
        self.label.bind('<B3-Motion>', lambda e: self._move(e, 3))
        self.label.bind('<MouseWheel>', lambda e: self._zoom(-e.delta / 120))
        self.label.bind('<Button-4>', lambda e: self._zoom(-1))
        self.label.bind('<Button-5>', lambda e: self._zoom(1))
        self.root.bind('<Key>', self._key)
        self.last = self.hud_last = 0.0
        self.col = None
        self.jobs, self.frames = queue.Queue(1), queue.Queue(1)
        self.busy = False
        self.copy = mujoco.MjData(m)
        self.thread = threading.Thread(target=self._render, daemon=True)
        self.thread.start()
        self._pace_init(speed)

    # ---- its input -------------------------------------------------------------------------------------------------
    def _closed(self):
        self.closed = True

    def _press(self, e):
        self.drag = (e.x, e.y)

    def _move(self, e, button):
        if self.drag is None:
            return
        dx, dy = e.x - self.drag[0], e.y - self.drag[1]
        self.drag = (e.x, e.y)
        action = mujoco.mjtMouse.mjMOUSE_MOVE_V if button == 3 or e.state & 0x1 else mujoco.mjtMouse.mjMOUSE_ROTATE_V
        h = max(1, self.label.winfo_height())
        mujoco.mjv_moveCamera(self.r.model, action, dx / h, dy / h, self.scene, self.cam)

    def _zoom(self, steps):
        mujoco.mjv_moveCamera(self.r.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * steps, self.scene, self.cam)

    def _key(self, e):
        c = e.char
        if c == 'f':
            self.follow = not self.follow
        elif c == 's':
            self.rays_on = not self.rays_on
        elif c == ' ':
            self.paused = not self.paused
        elif c == '.':
            self.paused = True
            self.more += 1
        elif c in ('+', '=', '-'):
            pace = self.speed if self.speed > 0 else math.inf
            other = [p for p in self.PACES if ((p or math.inf) < pace if c == '-' else (p or math.inf) > pace)]
            if other:
                self.speed = other[-1 if c == '-' else 0]
        elif c == 't':
            self.at_touch = not self.at_touch
            self.touched = len(self.touches)
            self.say('it stops at its next touch' if self.at_touch else 'it goes on at a touch')
        if self.keys:
            code = TK_KEYS.get(e.keysym, ord(e.char.upper()) if len(e.char) == 1 else None)
            if code is not None:
                self.keys(code)

    # ---- its frames ------------------------------------------------------------------------------------------------
    def _render(self):
        """Its thread: each job (its state's copy, the camera, the size, the HUD's column) to a frame."""
        import numpy as np
        ren, size = None, None
        cam = mujoco.MjvCamera()
        while True:
            job = self.jobs.get()
            if job is None:
                break
            (vw, h), (lookat, dist, elev, azim), col, rays = job
            if size != (vw, h):
                if ren is not None:
                    ren.close()
                ren, size = mujoco.Renderer(self.r.model, h, vw), (vw, h)
            cam.lookat[:], cam.distance, cam.elevation, cam.azimuth = lookat, dist, elev, azim
            ren.update_scene(self.copy, cam)
            SensorRays.draw(ren.scene, rays)
            frame = np.concatenate([ren.render(), col], axis=1)
            self.frames.put(frame)
        if ren is not None:
            ren.close()

    def maybe_frame(self, fast=False):
        self._frame()
        self.hud.speed = self._pace(fast, time.monotonic(), self.r.fw.time_ms())
        if self.at_touch and len(self.touches) > self.touched:
            self.paused, self.at_touch = True, False
            self.say(f'stopped at its touch: {self.touches[-1][1]}')
        if self.paused:
            self.hud.speed = 'stopped'
            while self.paused and not self.more:
                self._frame()
                time.sleep(0.01)
            self.more = max(0, self.more - 1)
            self._again()

    def _frame(self):
        """Its last frame shown and its next asked for, if it is time; its keys and its mouse."""
        if self.closed:
            raise WindowClosed('window closed')
        now = time.monotonic()
        self._show()
        if not self.busy and now - self.last > 1 / self.FPS:
            self._job(now)
            self.last = now

    def _job(self, now):
        off = self.r.model.vis.global_
        w, h = self.label.winfo_width(), self.label.winfo_height()
        if w < 320 or h < 240:      # not shown yet
            w, h = self.w, self.h
        h = min(h, off.offheight)
        if self.col is None or self.col.shape[0] != h or now - self.hud_last > 1 / self.HUD_HZ:
            self.hud.status, self.hud.clock = self.status, self.clock
            self.col = self.hud.column(h)
            self.hud_last = now
        vw = max(64, min(w - self.col.shape[1], off.offwidth))
        if self.follow:
            x, y, _ = self.r.pose()
            look, target = self.cam.lookat, (x / 1000, y / 1000, 0.0)
            for i in range(3):
                look[i] = 0.8 * look[i] + 0.2 * target[i]
        mujoco.mj_copyData(self.copy, self.r.model, self.r.data)
        cam = (self.cam.lookat.copy(), self.cam.distance, self.cam.elevation, self.cam.azimuth)
        self.busy = True
        self.jobs.put(((vw, h), cam, self.col, self.rays.now() if self.rays_on else ()))

    def _show(self):
        """Its last frame, if its thread has one, to the window; the window's events."""
        import queue
        from PIL import Image, ImageTk
        try:
            frame = self.frames.get_nowait()
        except queue.Empty:
            if time.monotonic() - self.last > 0.05:
                self.root.update()
            return
        self.busy = False
        self.photo = ImageTk.PhotoImage(Image.fromarray(frame))
        self.label.configure(image=self.photo)
        self.root.update()

    def heard(self, line):
        self.hud.heard(line)

    def say(self, text):
        self.hud.say(text)

    def close(self):
        import queue
        for q in (self.frames, self.jobs):      # its thread not left waiting on either
            try:
                q.get_nowait()
            except queue.Empty:
                pass
        self.jobs.put(None)
        self.thread.join(2)
        try:
            self.root.destroy()
        except Exception:       # already gone
            pass


def _in_all(name):
    return property(lambda s: getattr(s.parts[0], name), lambda s, v: [setattr(p, name, v) for p in s.parts])


class Both:
    """The video and the window at once (--record without --headless), or the video and the trace: Both(Recorder(...),
    Viewer(...)). Same calls as Recorder."""

    def __init__(self, *parts):
        self.parts = list(parts)

    status, clock, touches = _in_all('status'), _in_all('clock'), _in_all('touches')

    def maybe_frame(self, fast=False):
        for p in self.parts:
            p.maybe_frame(fast)

    def heard(self, line):
        for p in self.parts:
            p.heard(line)

    def say(self, text):
        for p in self.parts:
            p.say(text)

    def close(self):
        for p in self.parts:
            p.close()


def add_view_args(p):
    p.add_argument('--headless', action='store_true', help='no window (--record then records without showing it)')
    p.add_argument('--record', metavar='MP4')
    p.add_argument('--record-speed', type=float, default=1.0, help='the pace of window and video (x real time)')
    p.add_argument('--camera', choices=('follow', 'fixed'), default='follow',
                   help="the video's camera: following the robot, or the whole maze from above, still")
    p.add_argument('--rays', action='store_true', help="its distance sensors' rays drawn (window and video)")
    p.add_argument('--no-hud', action='store_true', help='no HUD beside the run (window and video), as before it')
    p.add_argument('--trace', metavar='NPZ', help='no window: its pose, joints, motors and sensors every 10 ms to this '
                   'file (ratasim trace: as a table)')
    from .start import add_start_arg
    add_start_arg(p)


def no_screen():
    return sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


def folders(a):
    """The folders of the files a run leaves at its end (--record, --trace, --json, --log) made at its start: a run is
    not lost for a folder that was not there."""
    for name in ('record', 'trace', 'json', 'log'):
        path = getattr(a, name, None)
        if path and os.path.dirname(path):
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
            except OSError as e:
                raise SystemExit(f'ratasim: --{name} {path}: {e.strerror}')


def make_view(robot, a, title, led=None, clock=None):
    """What shows the run: a video and MuJoCo's window (--record; no window with --headless), else (--headless, or no screen) nothing.
    clock: a Stopwatch it shows. --trace: its run to a file (ratasim/trace.py), no window; with --record, its video too."""
    hud = not getattr(a, 'no_hud', False)
    folders(a)

    def video():
        return Recorder(robot, a.record, title, speed=a.record_speed, led=led, camera=a.camera, hud=hud, rays=a.rays)
    if a.trace:
        from .trace import Tracer
        view = Tracer(robot, a.trace)
        if a.record:
            view = Both(video(), view)
    elif a.record and (a.headless or no_screen()):
        view = video()
    elif a.record:
        view = Both(video(), window(robot, a.record_speed, hud, title, led, rays=a.rays))
    elif a.headless:
        return None
    elif no_screen():
        print('no screen (DISPLAY): running headless')
        return None
    else:
        view = window(robot, a.record_speed, hud, title, led, rays=a.rays)
    view.clock = clock
    return view


def window(robot, speed, hud, title, led, key_callback=None, follow=False, rays=False):
    """The window on a run: with the HUD (Window), or MuJoCo's own (--no-hud: Viewer; also without tkinter)."""
    if hud:
        try:
            import tkinter  # noqa: F401
        except ImportError:
            print("no tkinter (on Debian and Ubuntu: apt install python3-tk): MuJoCo's window, without the HUD")
            return Viewer(robot, speed, key_callback=key_callback, follow=follow)
        print(f'its window: {Window.KEYS}')
        return Window(robot, speed, key_callback=key_callback, follow=follow, title=title, led=led, rays=rays)
    return Viewer(robot, speed, key_callback=key_callback, follow=follow)


def time_limit(a, view, default):
    """--max-s if given; else none with a window (it runs until it is closed), else the robot's default."""
    if a.max_s is not None:
        return a.max_s
    return math.inf if isinstance(view, (Viewer, Window)) else default
