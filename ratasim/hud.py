"""The HUD beside a run, in the window and in its video: a neon column in the robot monitor's look (Ratatron's).

Hud(robot, title, led).column(height) -> an RGB image (height, width, 3), its width COLUMN_W * height / 1080:
  ROBOT    its name, maker and chip, its LEDs
  RUN      what it is doing (its runner's status), its stopwatch (.clock) and the pace (x8 between runs)
  MAZE     the maze's walls and goal, its trail, and its time, pose, cell and speed
  CONSOLE  the lines its firmware prints (.heard(line)), the simulator's in another colour ('» sim: ...')
Its static parts (fonts, the maze's walls with their glow, the frames, the name) are drawn once: a column costs
about 5 ms at 1080 high.
"""
import math
import os
import re
from collections import deque

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

FONT_DIR = '/usr/share/fonts/truetype/dejavu'
CYAN, MAG, PURP, GRN, AMBER = (40, 215, 255), (235, 60, 200), (140, 80, 255), (30, 220, 130), (255, 200, 60)
WHITE, DIM, BG, PANEL = (225, 230, 240), (110, 120, 145), (4, 4, 10), (8, 8, 16)
CELL_MM = 180.0
COLUMN_W = 560          # at 1080 high
ANSI = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]|[\x00-\x08\x0b-\x1f\x7f]')

# Each robot's package: its name, its maker, what it carries (the README's grid)
ROSTER = {
    'ratatron': ('Ratatron', 'JavierIH', 'STM32F103 · 4 Sharp IR · no gyro'),
    'ratatron2': ('Ratatron II', 'JavierIH', 'STM32F446 · 4 IR · gyro · fan · 4 wheels'),
    'zorobot': ('ZoroBot3', 'OPRobots', 'STM32F405 · 4 IR · gyro · fan'),
    'koguma': ('KOGUMA-CHAN Mk3', 'Tokoro0917', 'STM32F446 · 4 IR · gyro · fan'),
    'fujin': ('Fujin', 'Team Raiju', 'STM32G474 · 4 IR · gyro · fan'),
    'kerise': ('KERISE v1', 'kerikun11', 'STM32F405 · 4 IR · gyro'),
    'futura': ('Futura', 'Green Ye', 'STM32F405 · 4 IR · gyro'),
    'ukmarsbot': ('UKMARSBOT', 'UKMARS', 'ATmega328P · 4 IR · N20 motors'),
    'gamusino': ('Gamusino', 'turmandreams', 'ESP32 · 4 IR · gyro · fan'),
    'bulebule': ('Bulebule', 'Bulebots', 'STM32F103 · 4 IR · gyro · 4 wheels'),
    'nezumibot': ('NezumiBot', 'OPRobots', 'STM32F401 · 4 Sharp IR · N20 motors'),
    'perenquen': ('Perenquén', 'supernudo', 'dsPIC33EP512MC806 · 4 IR · gyro · 4 wheels'),
    'miniskybot': ('Miniskybot', 'Obijuan', 'ATmega328 · 1 ultrasonic · hacked servos'),
    'ocelli': ('Ocelli', 'Kuwamai', 'STM32F405 · 4 IR · gyro · 4 wheels'),
    'mmkit': ('MMkit', 'UTAD, Globaltronic · Peter Harrison', 'ATmega32U4 · 4 IR · steppers'),
}


def robot_info(robot, title):
    """(name, maker, chip) of the robot: its package's in ROSTER, else its runner's title ('Name (maker)')."""
    slug = type(robot).__module__.split('.')[1] if type(robot).__module__.startswith('ratasim.') else ''
    if slug in ROSTER:
        return ROSTER[slug]
    m = re.match(r'(.*?)\s*\((.*)\)\s*$', title or '')
    return (m.group(1), m.group(2), '') if m else (title or '', '', '')


_F = {}


def font(size, bold=False):
    k = (int(size), bold)
    if k not in _F:
        name = 'DejaVuSansMono-Bold.ttf' if bold else 'DejaVuSansMono.ttf'
        try:
            _F[k] = ImageFont.truetype(os.path.join(FONT_DIR, name), max(6, int(size)))
        except OSError:
            _F[k] = ImageFont.load_default()
    return _F[k]


def gradient_text(text, size, cols=(PURP, MAG, CYAN)):
    """text in a gradient left to right, glowing, on transparent."""
    f = font(size, True)
    x1, y1 = f.getbbox(text)[2:]
    pad = max(2, int(size / 8))
    w, h = x1 + 2 * pad, y1 + 2 * pad
    mask = Image.new('L', (w, h), 0)
    ImageDraw.Draw(mask).text((pad, pad), text, font=f, fill=255)
    c = np.array(cols, float)
    seg = np.clip(np.linspace(0, 1, w) * (len(cols) - 1), 0, len(cols) - 1 - 1e-6)
    i = seg.astype(int)
    fr = (seg - i)[:, None]
    rgb = (c[i] * (1 - fr) + c[i + 1] * fr).astype(np.uint8)
    im = Image.fromarray(np.ascontiguousarray(np.broadcast_to(rgb, (h, w, 3)))).convert('RGBA')
    im.putalpha(mask)
    return Image.alpha_composite(im.filter(ImageFilter.GaussianBlur(pad)), im)


class Hud:
    """The column beside a run. .status (what it is doing), .clock (a Stopwatch) and .fast (its pace is x8) are
    set by the view each frame; .heard(line) each line its firmware prints."""

    def __init__(self, robot, title='', led=None, lines=40):
        self.r, self.led = robot, led
        self.name, self.maker, self.chip = robot_info(robot, title)
        self.status, self.clock, self.speed = '', None, 1.0
        self.console = deque(maxlen=lines)
        self.trail = deque(maxlen=6000)
        self.last = None            # (t s, x, y) of its last column, for its speed
        self.v = 0.0
        self.base = None

    def heard(self, line):
        line = ANSI.sub('', line.expandtabs(4)).strip()
        if line:
            self.console.append(line)

    def say(self, text):
        self.heard('» sim: ' + text)

    # ---- the static layer ----------------------------------------------------------------------------------------
    def _static(self, h):
        s = self.s = h / 1080
        w = self.w = int(round(COLUMN_W * s))
        im = Image.new('RGB', (w, h), BG)
        d = ImageDraw.Draw(im)
        p, gap = int(16 * s), int(34 * s)
        y = int(22 * s)
        self.box_robot = (p, y, w - p, y + int(128 * s))
        y = self.box_robot[3] + gap
        self.box_run = (p, y, w - p, y + int(84 * s))
        y = self.box_run[3] + gap
        side = w - 2 * p - int(28 * s)
        self.box_maze = (p, y, w - p, y + int(18 * s) + side + int(62 * s))
        self.box_cons = (p, self.box_maze[3] + gap, w - p, h - p)
        for box, label, col in ((self.box_robot, 'ROBOT', MAG), (self.box_run, 'RUN', AMBER),
                                (self.box_maze, 'MAZE', CYAN), (self.box_cons, 'CONSOLE', GRN)):
            x0, y0, x1, y1 = box
            d.rectangle(box, fill=PANEL, outline=col, width=max(1, int(2 * s)))
            lf = font(16 * s, True)
            d.rectangle((x0 + 12 * s, y0 - 11 * s, x0 + 24 * s + lf.getlength(label), y0 + 11 * s), fill=BG)
            d.text((x0 + 18 * s, y0 - 10 * s), label, font=lf, fill=col)
        x0, y0 = self.box_robot[:2]
        size = 40 * s
        while size > 12 and font(size, True).getlength(self.name) > self.box_robot[2] - x0 - 40 * s:
            size -= 2
        g = gradient_text(self.name, size)
        im.paste(g, (int(x0 + 14 * s), int(y0 + 12 * s)), g)
        d.text((x0 + 18 * s, y0 + 74 * s), self.maker, font=font(18 * s), fill=WHITE)
        d.text((x0 + 18 * s, y0 + 98 * s), self.chip, font=font(15 * s), fill=DIM)
        # the maze: its goal and walls, glowing
        from .maze import E, N, S, W as Wd
        m = self.r.maze
        n = m.size
        mx, my = self.box_maze[0] + int(14 * s), self.box_maze[1] + int(18 * s)
        c = side / n
        lay = Image.new('RGBA', (w, h), (0, 0, 0, 0))
        ld = ImageDraw.Draw(lay)
        for gx, gy in m.goal():
            ld.rectangle((mx + gx * c + 2, my + (n - 1 - gy) * c + 2, mx + (gx + 1) * c - 2, my + (n - gy) * c - 2),
                         fill=MAG + (90,))
        lw = max(1, int(round(2 * s)))
        for x in range(n):
            for yy in range(n):
                X0, X1, Y0, Y1 = mx + x * c, mx + (x + 1) * c, my + (n - 1 - yy) * c, my + (n - yy) * c
                for dd, seg in ((N, (X0, Y0, X1, Y0)), (S, (X0, Y1, X1, Y1)), (E, (X1, Y0, X1, Y1)),
                                (Wd, (X0, Y0, X0, Y1))):
                    if m.has(x, yy, dd):
                        ld.line(seg, fill=CYAN + (255,), width=lw)
        lay = Image.alpha_composite(lay.filter(ImageFilter.GaussianBlur(3 * s)), lay)
        im.paste(lay, (0, 0), lay)
        self.maze_xy, self.maze_c, self.n = (mx, my), c, n
        self.base = np.asarray(im).copy()

    def _px(self, x, y):
        k = self.maze_c / CELL_MM
        return self.maze_xy[0] + x * k, self.maze_xy[1] + self.n * self.maze_c - y * k

    # ---- a column --------------------------------------------------------------------------------------------------
    def column(self, h):
        """The column at h pixels high, now."""
        if self.base is None or self.base.shape[0] != h:
            self._static(h)
        s = self.s
        t = self.r.fw.time_ms() / 1000
        x, y, yaw = self.r.pose()[:3]
        if self.last is None or t < self.last[0]:       # a reset: its clock from 0 again
            self.trail.clear()
            self.last = (t, x, y)
        elif t - self.last[0] >= 0.05:
            self.v = math.hypot(x - self.last[1], y - self.last[2]) / 1000 / (t - self.last[0])
            self.last = (t, x, y)
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 4:
            self.trail.append((x, y))
        im = Image.fromarray(self.base)
        d = ImageDraw.Draw(im)
        # ROBOT: its LEDs, right-aligned on its maker's line
        if self.led:
            leds = self.led()
            leds = leds if isinstance(leds, list) else [leds]
            r0 = (9 if len(leds) == 1 else 6) * s
            for i, col in enumerate(reversed(leds)):
                cx = self.box_robot[2] - 18 * s - r0 - i * (2 * r0 + 4 * s)
                cy = self.box_robot[1] + 84 * s
                d.ellipse((cx - r0, cy - r0, cx + r0, cy + r0), fill=tuple(int(255 * v) for v in col), outline=DIM)
        # RUN: its status, its stopwatch, the pace
        x0, y0, x1, _ = self.box_run
        pace = f'x{self.speed:g}'
        pf, sf = font(16 * s, True), font(17 * s)
        room = x1 - 14 * s - pf.getlength(pace) - (x0 + 18 * s) - 12 * s
        status = self.status
        while status and sf.getlength(status) > room:
            status = status[:-2] + '…'
        d.text((x0 + 18 * s, y0 + 14 * s), status, font=sf, fill=AMBER)
        d.text((x1 - 14 * s - pf.getlength(pace), y0 + 14 * s), pace, font=pf, fill=DIM)
        clock = self.clock.text() if self.clock else ''
        d.text((x0 + 18 * s, y0 + 44 * s), clock, font=font(22 * s, True), fill=CYAN)
        # MAZE: its trail, the robot, its telemetry
        if len(self.trail) > 1:
            d.line([self._px(*q) for q in self.trail], fill=MAG, width=max(1, int(round(2 * s))))
        px, py = self._px(x, y)
        r1 = 5 * s
        d.ellipse((px - r1, py - r1, px + r1, py + r1), fill=WHITE)
        a = math.radians(yaw)       # its heading: 0 north, counterclockwise
        d.line((px, py, px - 12 * s * math.sin(a), py - 12 * s * math.cos(a)), fill=WHITE, width=max(1, int(2 * s)))
        bx0, _, bx1, by1 = self.box_maze
        ty = by1 - 60 * s
        cell = (int(x // CELL_MM), int(y // CELL_MM))
        f, fb = font(15 * s), font(15 * s, True)
        half = (bx1 - bx0) / 2
        for i, (k, val) in enumerate((('T', f'{t:.2f} s'), ('SPEED', f'{self.v:.2f} m/s'),
                                      ('POSE', f'{x:.0f}, {y:.0f} mm  {yaw:.0f}°'), ('CELL', f'{cell[0]}, {cell[1]}'))):
            cx, cy = bx0 + 18 * s + (i % 2) * half, ty + (i // 2) * 22 * s
            d.text((cx, cy), k, font=fb, fill=DIM)
            d.text((cx + 64 * s, cy), val, font=f, fill=WHITE)
        bar = (bx0 + half + 18 * s, ty + 42 * s, bx1 - 18 * s, ty + 50 * s)
        d.rectangle(bar, outline=DIM)
        d.rectangle((bar[0], bar[1], bar[0] + (bar[2] - bar[0]) * min(self.v / 4.0, 1.0), bar[3]), fill=GRN)
        # CONSOLE: its last lines
        cx0, cy0, cx1, cy1 = self.box_cons
        cf = font(15 * s)
        lh = 19 * s
        chars = int((cx1 - cx0 - 28 * s) / cf.getlength('M'))
        rows = max(0, int((cy1 - cy0 - 22 * s) / lh))
        for i, ln in enumerate(list(self.console)[-rows:] if rows else []):
            d.text((cx0 + 14 * s, cy0 + 14 * s + i * lh), ln[:chars], font=cf,
                   fill=MAG if ln.startswith('» sim') else GRN)
        return np.asarray(im)
