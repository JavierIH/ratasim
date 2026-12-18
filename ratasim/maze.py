"""Mazes: walls of an n x n micromouse maze, the text format of github.com/micromouseonline/mazefiles, a generator.

Cell (x, y): x east, y north, the start (0, 0) in the south-west corner, facing north (the firmware's convention).
"""
import os
import random

from . import paths

N, E, S, W = 1, 2, 4, 8
STEP = {N: (0, 1), E: (1, 0), S: (0, -1), W: (-1, 0)}
OPPOSITE = {N: S, E: W, S: N, W: E}


MAZES = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mazes')   # the bundled ones


class Maze:
    def __init__(self, size=16):
        self.size = size
        # walls[x][y]: bit mask of the cell's walls; every wall is stored in both cells
        self.walls = [[0] * size for _ in range(size)]
        for i in range(size):
            self.walls[i][0] |= S
            self.walls[i][size - 1] |= N
            self.walls[0][i] |= W
            self.walls[size - 1][i] |= E

    def goal(self):
        """The competition's goal: the centre 2x2 cells (an odd size: the centre cell)."""
        h = self.size // 2
        return [(h - 1, h - 1), (h, h - 1), (h - 1, h), (h, h)] if self.size % 2 == 0 else [(h, h)]

    def has(self, x, y, d):
        return bool(self.walls[x][y] & d)

    def set(self, x, y, d, present=True):
        dx, dy = STEP[d]
        nx, ny = x + dx, y + dy
        inside = 0 <= nx < self.size and 0 <= ny < self.size
        if not inside:
            present = True      # the border is always a wall
        for cx, cy, cd in ((x, y, d), (nx, ny, OPPOSITE[d])):
            if 0 <= cx < self.size and 0 <= cy < self.size:
                if present:
                    self.walls[cx][cy] |= cd
                else:
                    self.walls[cx][cy] &= ~cd

    def segments(self):
        """Every wall once: (x, y, 'h') the south wall of row y (y = size: the north border), (x, y, 'v') the
        west wall of column x (x = size: the east border)."""
        n = self.size
        for y in range(n + 1):
            for x in range(n):
                if (y < n and self.has(x, y, S)) or (y == n and self.has(x, n - 1, N)):
                    yield x, y, 'h'
        for x in range(n + 1):
            for y in range(n):
                if (x < n and self.has(x, y, W)) or (x == n and self.has(n - 1, y, E)):
                    yield x, y, 'v'

    def reachable(self, start=(0, 0)):
        """The cells a robot can get to from start."""
        seen, todo = {start}, [start]
        while todo:
            x, y = todo.pop()
            for d, (dx, dy) in STEP.items():
                c = (x + dx, y + dy)
                if not self.has(x, y, d) and c not in seen:
                    seen.add(c)
                    todo.append(c)
        return seen

    def problems(self):
        """What would keep a competition's firmware from running in it (warnings; empty: none): a goal it cannot
        reach from the start, a start cell open to the east (the rules wall it on three sides: firmware relies on
        it), a size other than 16 (most firmware are built for 16 x 16)."""
        out = []
        if self.size != 16:
            out.append(f'a {self.size} x {self.size} maze: most robots\' firmware is built for 16 x 16')
        if not set(self.goal()) & self.reachable():
            out.append(f'its goal {self.goal()} cannot be reached from the start cell')
        if not self.has(0, 0, E):
            out.append('its start cell has no east wall (the rules wall it on three sides)')
        return out

    # ---- text --------------------------------------------------------------------------------------------
    @classmethod
    def parse(cls, text):
        lines = [l.rstrip('\r\n').lstrip('\ufeff') for l in text.splitlines()]
        lines = [l for l in lines if l[:1] in ('o', '|', '+')]     # no headers (e.g. the OSHWDEM generator's)
        size = (len(lines) - 1) // 2
        if size < 2 or len(lines) != 2 * size + 1:
            raise ValueError(f"not a maze file: {len(lines)} lines")
        m = cls(size)

        def at(line, col):
            return line[col] if col < len(line) else ' '
        for row in range(size):
            y = size - 1 - row
            top, mid = lines[2 * row], lines[2 * row + 1]
            bottom = lines[2 * row + 2]
            for x in range(size):
                m.set(x, y, N, at(top, 4 * x + 2) not in ' ')
                m.set(x, y, S, at(bottom, 4 * x + 2) not in ' ')
                m.set(x, y, W, at(mid, 4 * x) not in ' ')
                m.set(x, y, E, at(mid, 4 * x + 4) not in ' ')
        return m

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls.parse(f.read())

    def text(self):
        n, out = self.size, []
        for row in range(n):
            y = n - 1 - row
            out.append('o' + ''.join(('---' if self.has(x, y, N) else '   ') + 'o' for x in range(n)))
            out.append(''.join(('|' if self.has(x, y, W) else ' ') + '   ' for x in range(n))
                       + ('|' if self.has(n - 1, y, E) else ' '))
        out.append('o' + '---o' * n)
        return '\n'.join(out) + '\n'

    # ---- generator -----------------------------------------------------------------------------------------
    @classmethod
    def generate(cls, seed=None, size=16, loops=0.08, goal=None):
        """A maze by the competition rules: walls on three sides of the start, the goal (default the centre 2x2)
        open inside with one way in, a wall on every post except the goal's centre; `loops`: share of the
        interior walls removed afterwards (alternative routes)."""
        rng = random.Random(seed)
        m = cls(size)
        for x in range(size):
            for y in range(size):
                m.walls[x][y] = N | E | S | W
        if goal is None:
            goal = m.goal()
        goal_set = set(goal)
        for (x, y) in goal:
            for d, (dx, dy) in STEP.items():
                if (x + dx, y + dy) in goal_set:
                    m.set(x, y, d, False)
        # depth-first carving over the other cells, never through the start's east wall
        start_east = {((0, 0), (1, 0)), ((1, 0), (0, 0))}
        seen = set(goal_set) | {(0, 0)}
        stack = [(0, 0)]
        while stack:
            x, y = stack[-1]
            options = [(d, x + dx, y + dy) for d, (dx, dy) in STEP.items()
                       if 0 <= x + dx < size and 0 <= y + dy < size and (x + dx, y + dy) not in seen
                       and ((x, y), (x + dx, y + dy)) not in start_east]
            if not options:
                stack.pop()
                continue
            d, nx, ny = rng.choice(options)
            m.set(x, y, d, False)
            seen.add((nx, ny))
            stack.append((nx, ny))
        # one way into the goal
        doors = [(x, y, d) for (x, y) in goal for d, (dx, dy) in STEP.items()
                 if 0 <= x + dx < size and 0 <= y + dy < size and (x + dx, y + dy) not in goal_set]
        x, y, d = rng.choice(doors)
        m.set(x, y, d, False)
        # loops: remove interior walls that keep a wall on both their posts
        candidates = [(x, y, d) for x in range(size) for y in range(size) for d in (N, E)
                      if m.has(x, y, d) and 0 <= x + STEP[d][0] < size and 0 <= y + STEP[d][1] < size
                      and (x, y) not in goal_set and (x + STEP[d][0], y + STEP[d][1]) not in goal_set
                      and not (x == 0 and y == 0 and d == E)]
        rng.shuffle(candidates)
        for x, y, d in candidates[:int(loops * len(candidates))]:
            m.set(x, y, d, False)
            if not all(m.post_has_wall(px, py) for px, py in m.posts_of(x, y, d)):
                m.set(x, y, d, True)
        return m

    def posts_of(self, x, y, d):
        if d == N:
            return [(x, y + 1), (x + 1, y + 1)]
        if d == E:
            return [(x + 1, y), (x + 1, y + 1)]
        if d == S:
            return [(x, y), (x + 1, y)]
        return [(x, y), (x, y + 1)]

    def post_has_wall(self, px, py):
        """Post at the corner (px, py) (south-west corner of cell (px, py)): touches at least one wall."""
        n = self.size
        if px in (0, n) or py in (0, n):
            return True
        return (self.has(px - 1, py, E) or self.has(px - 1, py - 1, E)     # the walls north and south of it
                or self.has(px, py - 1, N) or self.has(px - 1, py - 1, N))  # the walls east and west of it


def maze_names():
    """{name: file} of every maze known by name: ratasim/mazes's, then the classic competition mazes of
    external/mazefiles (none if that submodule is not downloaded)."""
    names = {}
    for folder in (paths.CLASSIC_MAZES, MAZES):
        if os.path.isdir(folder):
            names.update({f[:-4]: os.path.join(folder, f) for f in os.listdir(folder) if f.endswith('.txt')})
    return names


def _inside(path, folder):
    path, folder = os.path.realpath(path), os.path.realpath(folder)
    return os.path.commonpath([path, folder]) == folder


def maze_path(name):
    """A maze file, or the name of one: of ratasim/mazes (`oshwdem2026`) or a classic one of external/mazefiles
    (`japan2000`, `classic/japan2000`), that submodule downloaded the first time one of its mazes is asked for
    (`ratasim mazes` lists them all). Of the submodule only `classic/` is loaded: its half-size and training mazes are
    refused, by name or by file. Every maze is built from its text when the scene is made: no model of it is stored."""
    if os.path.exists(name):
        if _inside(name, paths.MAZEFILES) and not _inside(name, paths.CLASSIC_MAZES):
            raise SystemExit(f'{name}: only the classic mazes of external/mazefiles are loaded (classic/)')
        try:
            Maze.load(name)
        except (ValueError, UnicodeDecodeError, IsADirectoryError) as e:
            raise SystemExit(f'{name}: not a maze ({e}). A maze file is the text format of '
                             'github.com/micromouseonline/mazefiles: rows of posts (o) and walls (---, |), '
                             'its south-west cell the start; `ratasim mazes --show japan2000` draws one')
        return name
    key = name[:-4] if name.endswith('.txt') else name
    if key.startswith('classic/'):
        key = key[len('classic/'):]
    for attempt in (0, 1):
        names = maze_names()
        if key in names:
            return names[key]
        if attempt or not paths._empty('external/mazefiles'):
            break
        message = paths.require('mazes')            # not a bundled one and the submodule empty: offer to download it
        if message:
            raise SystemExit(f'no maze {name!r} among the bundled ones; for the competition mazes, {message}')
    import difflib
    close = difflib.get_close_matches(key, list(names), n=5)
    raise SystemExit(f'no maze {name!r}' + (f' (close: {", ".join(close)})' if close else '')
                     + '; `ratasim mazes` lists them (of external/mazefiles, only the classic ones)')
