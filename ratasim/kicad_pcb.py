"""A KiCad board's two faces drawn as textures, from its .kicad_pcb (KiCad 6 and later, read at build time): its
tracks and its pours under its solder mask, its pads where the mask opens, its holes, its silkscreen (lines, arcs,
circles, rectangles, polygons and its texts: its parts' references and its own). KOGUMA's (koguma/pcb.py) and
Ocelli's (ocelli/cad.py).

Frames: KiCad's in mm, y down. A texture is drawn as KiCad's top view (its rows along KiCad's y), the bottom face's
too (seen through the board): a mesh's UVs on it are ((x - x0) / (x1 - x0), 1 - (y - y0) / (y1 - y0)) for a point
(x, y) in KiCad and the frame textures() returns.
"""
import math
import os
import re

# A black solder mask, its copper a shade lighter under it, gold pads (ENIG), white silkscreen (KOGUMA's)
COLOURS = dict(mask=(16, 16, 18), copper=(34, 34, 37), pad=(206, 168, 92), silk=(236, 236, 232), drill=(8, 8, 8))


def parse(text):
    """KiCad's S-expressions as nested lists of strings."""
    stack = [[]]
    for tok in re.findall(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()"]+', text):
        if tok == '(':
            stack.append([])
        elif tok == ')':
            node = stack.pop()
            stack[-1].append(node)
        else:
            stack[-1].append(tok[1:-1] if tok[0] == '"' else tok)
    return stack[0][0]


def find(node, key):
    """Its children of that name."""
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def one(node, key):
    """Its first child of that name, or None."""
    return next(iter(find(node, key)), None)


def xy(node):
    return float(node[1]), float(node[2])


def rot(x, y, deg):
    """A footprint's point rotated as KiCad does (its angles counter-clockwise on screen, y down)."""
    a = math.radians(deg)
    return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)


def at(node):
    """Its (at x y [angle] [unlocked]): x, y, angle."""
    a = [float(v) for v in one(node, 'at')[1:] if v != 'unlocked']
    return a[0], a[1], (a[2] if len(a) > 2 else 0.0)


def width(g):
    s = one(g, 'stroke')
    w = one(s, 'width') if s else one(g, 'width')
    return float(w[1]) if w else 0.12


def arc3(a, m, b, step=6.0):
    """Points along the arc from a through m to b."""
    (ax, ay), (mx, my), (bx, by) = a, m, b
    d = 2 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    if abs(d) < 1e-9:
        return [a, b]
    ux = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay) + (bx * bx + by * by) * (ay - my)) / d
    uy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx) + (bx * bx + by * by) * (mx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    t0, tm, t1 = (math.atan2(p[1] - uy, p[0] - ux) for p in (a, m, b))
    span = (t1 - t0) % (2 * math.pi)
    if (tm - t0) % (2 * math.pi) > span:          # through m the other way round
        span -= 2 * math.pi
    n = max(2, int(abs(math.degrees(span)) / step))
    return [(ux + r * math.cos(t0 + span * i / n), uy + r * math.sin(t0 + span * i / n)) for i in range(n + 1)]


class Pcb:
    """A board in its .kicad_pcb; max_y: KiCad y past which its panel holds other boards (KOGUMA's encoders'),
    left out."""

    def __init__(self, path, max_y=None, px_mm=24, colours=COLOURS):
        self.path, self.max_y, self.px_mm, self.colours = path, max_y, px_mm, colours
        self._board = None

    def board(self):
        if self._board is None:
            with open(self.path, encoding='utf-8') as f:
                self._board = parse(f.read())
        return self._board

    def frame(self):
        """Its board's extent in KiCad (x0, y0, x1, y1) mm: its Edge.Cuts (above max_y)."""
        pts = []
        for g in self.board()[1:]:
            if isinstance(g, list) and g[0] in ('gr_line', 'gr_arc') and one(g, 'layer')[1] == 'Edge.Cuts':
                p = [xy(one(g, k)) for k in ('start', 'mid', 'end') if one(g, k)]
                if self.max_y is None or max(y for _, y in p) < self.max_y:
                    pts += arc3(*p) if len(p) == 3 else p
        xs, ys = zip(*pts)
        return min(xs), min(ys), max(xs), max(ys)

    def footprints(self):
        """Its footprints (above max_y): (library name, reference, side 'F' or 'B', (x, y, rotation), node)."""
        out = []
        for f in find(self.board(), 'footprint'):
            x, y, r = at(f)
            if self.max_y is not None and y > self.max_y:
                continue
            ref = next((p[2] for p in find(f, 'property') if p[1] == 'Reference'), '')
            if not ref:                                 # KiCad 6: its reference an fp_text
                ref = next((t[2] for t in find(f, 'fp_text') if t[1] == 'reference'), '')
            out.append((f[1], ref, one(f, 'layer')[1][0], (x, y, r), f))
        return out

    @staticmethod
    def pads(f, place):
        """A footprint's pads: (shape, (x, y) KiCad, rotation, (w, h), drill, layers)."""
        x, y, r = place
        out = []
        for p in find(f, 'pad'):
            px, py, prot = at(p)
            dx, dy = rot(px, py, r)
            drill = one(p, 'drill')
            d = float(drill[1]) if drill and len(drill) > 1 and drill[1] != 'oval' else 0.0
            size = one(p, 'size')
            out.append((p[3], (x + dx, y + dy), prot if len([v for v in one(p, 'at') if v != 'unlocked']) > 3 else r,
                        (float(size[1]), float(size[2])), d, one(p, 'layers')[1:]))
        return out

    def silk(self, side, texts=True):
        """What its silkscreen draws on a side: ('seg', points, width), ('circle', c, r, width), ('poly', points),
        ('text', text, (x, y), angle, height, mirrored); texts: its board's own texts too (gr_text)."""
        layer = f'{side}.SilkS'
        out = []

        def shape(g, place):
            kind = g[0].split('_')[1]
            w = width(g)
            fill = one(g, 'fill')
            filled = fill is not None and fill[1] in ('yes', 'solid')
            if kind == 'line':
                out.append(('seg', [place(xy(one(g, 'start'))), place(xy(one(g, 'end')))], w))
            elif kind == 'arc':
                out.append(('seg', [place(p) for p in arc3(*(xy(one(g, k)) for k in ('start', 'mid', 'end')))], w))
            elif kind == 'circle':
                c, e = place(xy(one(g, 'center'))), place(xy(one(g, 'end')))
                out.append(('circle', c, math.dist(c, e), 0 if filled else w))
            elif kind == 'rect':
                (ax, ay), (bx, by) = xy(one(g, 'start')), xy(one(g, 'end'))
                pts = [place(p) for p in ((ax, ay), (bx, ay), (bx, by), (ax, by), (ax, ay))]
                out.append(('poly', pts) if filled else ('seg', pts, w))
            elif kind == 'poly':
                pts = [place(xy(p)) for p in find(one(g, 'pts'), 'xy')]
                out.append(('poly', pts) if filled else ('seg', pts + pts[:1], w))

        def text(t, s, place):
            if one(t, 'hide') or 'hide' in t or not s or s.startswith('${'):
                return
            tx, ty, angle = at(t)
            eff = one(t, 'effects')
            h = float(one(one(eff, 'font'), 'size')[1])
            j = one(eff, 'justify')
            out.append(('text', s, place((tx, ty)), angle, h, bool(j and 'mirror' in j)))

        for g in self.board()[1:]:
            if not (isinstance(g, list) and one(g, 'layer') and one(g, 'layer')[1] == layer):
                continue
            if g[0].startswith('gr_') and g[0] != 'gr_text':
                shape(g, lambda p: p)
            elif g[0] == 'gr_text' and texts:
                text(g, g[1], lambda p: p)
        for _name, _ref, _side, (x, y, r), f in self.footprints():
            def place(p, x=x, y=y, r=r):
                dx, dy = rot(p[0], p[1], r)
                return x + dx, y + dy
            for g in f[1:]:
                if not isinstance(g, list) or not one(g, 'layer') or one(g, 'layer')[1] != layer:
                    continue
                if g[0] in ('fp_line', 'fp_arc', 'fp_circle', 'fp_rect', 'fp_poly'):
                    shape(g, place)
                elif g[0] in ('property', 'fp_text'):
                    text(g, g[2], place)
        return out

    def textures(self, out, prefix='pcb', texts=True):
        """<prefix>_top.png and <prefix>_bottom.png: each face as KiCad's top view draws it; returns its frame (KiCad
        mm). texts: its board's own texts too (gr_text; KOGUMA's left them out)."""
        from PIL import Image, ImageDraw, ImageFont
        x0, y0, x1, y1 = self.frame()
        x0, y0, x1, y1 = x0 - 0.5, y0 - 0.5, x1 + 0.5, y1 + 0.5
        k = self.px_mm
        c = self.colours
        size = (int(round((x1 - x0) * k)), int(round((y1 - y0) * k)))
        b = self.board()

        def px(p):
            return (p[0] - x0) * k, (p[1] - y0) * k

        vias = [(xy(one(v, 'at')), float(one(v, 'size')[1]), float(one(v, 'drill')[1])) for v in find(b, 'via')]
        for face, side in (('top', 'F'), ('bottom', 'B')):
            img = Image.new('RGB', size, c['mask'])
            d = ImageDraw.Draw(img)

            def line(pts, w, colour):
                r = max(w * k / 2, 0.6)
                q = [px(p) for p in pts]
                d.line(q, fill=colour, width=max(1, int(round(2 * r))))
                for cx, cy in q:
                    d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=colour)

            def disc(centre, r, colour):
                (cx, cy), r = px(centre), r * k
                d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=colour)

            # its copper, under its mask
            for z in find(b, 'zone'):
                for fp in find(z, 'filled_polygon'):
                    if one(fp, 'layer')[1] == f'{side}.Cu':
                        d.polygon([px(xy(p)) for p in find(one(fp, 'pts'), 'xy')], fill=c['copper'])
            for s in find(b, 'segment'):
                if one(s, 'layer')[1] == f'{side}.Cu':
                    line([xy(one(s, 'start')), xy(one(s, 'end'))], float(one(s, 'width')[1]), c['copper'])
            for centre, dia, _drill in vias:
                disc(centre, dia / 2, c['copper'])
            # its pads, where its mask opens
            for _name, _ref, _side, place, f in self.footprints():
                for shape, centre, r, (w, h), drill, layers in self.pads(f, place):
                    if not any(lay in (f'{side}.Cu', '*.Cu') for lay in layers):
                        continue
                    if shape == 'circle':
                        disc(centre, w / 2, c['pad'])
                    elif shape == 'oval' or (shape == 'roundrect' and min(w, h) < 0.6):
                        rr = min(w, h) / 2
                        a, e = rot((w / 2 - rr) if w > h else 0, (h / 2 - rr) if h >= w else 0, r)
                        line([(centre[0] - a, centre[1] - e), (centre[0] + a, centre[1] + e)], 2 * rr, c['pad'])
                    else:
                        corners = [rot(sx * w / 2, sy * h / 2, r) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                        d.polygon([px((centre[0] + a, centre[1] + e)) for a, e in corners], fill=c['pad'])
                    if drill:
                        disc(centre, drill / 2, c['drill'])
            for centre, _dia, drill in vias:
                disc(centre, drill / 2, c['drill'])
            # its silkscreen
            for it in self.silk(side, texts):
                if it[0] == 'seg':
                    line(it[1], it[2], c['silk'])
                elif it[0] == 'poly':
                    d.polygon([px(p) for p in it[1]], fill=c['silk'])
                elif it[0] == 'circle':
                    (cx, cy), r = px(it[1]), it[2] * k
                    if it[3]:
                        d.ellipse((cx - r, cy - r, cx + r, cy + r), outline=c['silk'],
                                  width=max(1, int(round(it[3] * k))))
                    else:
                        d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=c['silk'])
                else:
                    _kind, s, centre, angle, h, mirror = it
                    font = ImageFont.load_default(size=max(6, int(round(h * k / 0.72))))
                    s = s.replace('\\n', '\n')        # KiCad's line breaks
                    if '\n' in s:
                        box = ImageDraw.Draw(Image.new('L', (1, 1))).multiline_textbbox((0, 0), s, font=font,
                                                                                         align='center')
                        glyphs = Image.new('L', (int(math.ceil(box[2])) + 4, int(math.ceil(box[3])) + 4), 0)
                        ImageDraw.Draw(glyphs).multiline_text((2, 2), s, font=font, fill=255, align='center')
                    else:
                        box = font.getbbox(s)
                        glyphs = Image.new('L', (box[2] + 4, box[3] + 4), 0)
                        ImageDraw.Draw(glyphs).text((2, 2), s, font=font, fill=255)
                    glyphs = glyphs.crop(glyphs.getbbox() or (0, 0, 1, 1))
                    if mirror:
                        glyphs = glyphs.transpose(Image.FLIP_LEFT_RIGHT)
                    glyphs = glyphs.rotate(-angle if mirror else angle, expand=True, resample=Image.BICUBIC)
                    cx, cy = px(centre)
                    img.paste(c['silk'], (int(round(cx - glyphs.width / 2)), int(round(cy - glyphs.height / 2))),
                              glyphs)
            img.save(os.path.join(out, f'{prefix}_{face}.png'))
        return x0, y0, x1, y1
