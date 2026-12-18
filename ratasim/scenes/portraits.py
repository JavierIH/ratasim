"""A square picture of each robot, alone in a dark studio (the README's grid of supported robots), and the README's
picture of them in a maze.

    ratasim portraits [DIR]                 (default docs/images: robots/NAME.jpg, maze.jpg)
    ratasim portraits [DIR] --only NAME...  those robots' portraits only
"""
import argparse
import math
import os

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from .. import paths
from ..maze import Maze, maze_path
from . import common as K

SIZE = 900
ROBOTS = {      # file: prefix, camera distance (m), azimuth, elevation[, the height it looks at (m): 0.012]
    'ratatron': ('', 0.20, 215, -30),
    'zorobot3': ('z_', 0.18, 215, -32),
    'gamusino': ('g_', 0.17, 215, -32),
    'bulebule': ('b_', 0.22, 215, -30),
    'nezumibot': ('n_', 0.20, 215, -28),
    'perenquen': ('p_', 0.20, 215, -30),
    'fujin': ('f_', 0.20, 215, -30),
    'futura': ('u_', 0.18, 215, -32),
    'ukmarsbot': ('k_', 0.22, 215, -32),
    'miniskybot': ('m_', 0.27, 215, -26, 0.03),
    'kerise': ('e_', 0.155, 215, -30),
    'ratatron2': ('r2_', 0.20, 215, -30),
    'koguma': ('kg_', 0.20, 215, -30),
    'ocelli': ('oc_', 0.135, 215, -32),
    'mmkit': ('mk_', 0.23, 215, -32, 0.015),
}
SHADOW_CLIP = {'kerise': 0.15}   # its shadows' map over less than the scene (m): the small ones' shadows without steps
BEHIND = {'ratatron2': 0.012, 'mmkit': 0.022}     # its middle that far ahead of its origin (m): put that much behind
SKY = 'rgb1="0.17 0.18 0.21" rgb2="0.04 0.04 0.05"'          # a dark studio
STUDIO = ('<geom name="floor" type="plane" size="4 4 0.1" rgba="0.10 0.11 0.13 1" condim="3" friction="0.05 0.001 0.0001"/>'
          # the camera looks from +x +y (azimuth 215): the key light from its upper left (the shadow falls behind the
          # robot, to the right), a soft fill from its right, a faint rim from behind to lift the edges off the dark
          '<light directional="true" pos="1 0 2" dir="-1 0.05 -1.3" diffuse="0.8 0.8 0.78" castshadow="true"/>'
          '<light directional="true" pos="0 1 2" dir="-0.3 -0.95 -0.8" diffuse="0.3 0.3 0.33" castshadow="false"/>'
          '<light directional="true" pos="-1 -1 2" dir="0.8 0.6 -0.6" diffuse="0.25 0.25 0.28" castshadow="false"/>')


MAZE_BOTS = (     # prefix, cell (x, y), heading (deg), its trail (cells): each its own way, in the middle of the maze
    ('', 6.1, 5.5, 0, 0.9),          # Ratatron east along its corridor
    ('g_', 7.5, 6.25, 80, 0.55),     # Gamusino north through the gap (its trail short of the wall behind it)
    ('z_', 8.8, 6.5, 0, 1.1))        # ZoroBot3 east, the fastest


TRAIL = 48            # ghosts behind each robot in the maze picture: many and faint, a smooth streak


def maze_picture(out, w=1600, h=800):
    """Ratatron, Gamusino and ZoroBot3 in the middle of the maze, each going its own way, from above (no sky): a
    dimmer headlight and a key light from the side so that the walls have a lit and a shaded face, rendered at twice
    the size and scaled down (smooth edges). Behind each, its trail: the robot drawn again further back, fainter each
    time (the pixels where that frame differs from the maze without robots), a streak of its speed."""
    xml = K.scene_xml(Maze.load(maze_path('oshwdem2026')), gamusino=True)
    xml = xml.replace('<headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/>',
                      '<headlight ambient="0.22 0.22 0.24" diffuse="0.15 0.15 0.15" specular="0.05 0.05 0.05"/>')
    xml = xml.replace('</worldbody>', '<light directional="true" dir="-0.5 0.6 -1" diffuse="0.75 0.73 0.7" castshadow="true"/>'
                      '<light directional="true" dir="0.7 -0.3 -0.6" diffuse="0.2 0.22 0.26" castshadow="false"/>'
                      '</worldbody>', 1)
    m, d = K.compile(xml)
    m.vis.global_.offwidth, m.vis.global_.offheight = 2 * w, 2 * h
    m.vis.map.shadowclip = 0.8
    cell = K.C.CELL_MM * K.MM
    bots = [(K.Bot(m, d, prefix), x * cell, y * cell, math.radians(heading), trail * cell)
            for prefix, x, y, heading, trail in MAZE_BOTS]
    for bot, x, y, heading, _ in bots:
        bot.place(x, y, heading)
    for _ in range(600):
        mujoco.mj_step(m, d)
    settled = d.qpos.copy()
    ren, cam = mujoco.Renderer(m, 2 * h, 2 * w), mujoco.MjvCamera()
    cam.lookat[:] = (7.4 * cell, 6.0 * cell, 0.02)
    cam.distance, cam.azimuth, cam.elevation = 0.66, 110, -48

    def frame(back):
        """The scene with each robot that fraction of its trail back along its heading (None: all of them away)."""
        d.qpos[:] = settled
        for bot, x, y, heading, trail in bots:
            if back is None:
                d.qpos[bot.qadr:bot.qadr + 2] = (-50.0, -50.0)
            else:
                d.qpos[bot.qadr:bot.qadr + 2] = (x - back * trail * math.cos(heading), y - back * trail * math.sin(heading))
        mujoco.mj_forward(m, d)
        ren.update_scene(d, cam)
        return ren.render().astype(np.float32)

    bg = frame(None)
    img = bg.copy()
    for k in range(TRAIL, 0, -1):                       # the furthest ghost first, the nearest over it
        f = frame(k / TRAIL)
        mask = (np.abs(f - bg).max(axis=2, keepdims=True) > 12).astype(np.float32)
        alpha = 0.09 * (1 - k / (TRAIL + 1)) ** 1.6 * mask
        img = img * (1 - alpha) + f * alpha
    f = frame(0.0)
    mask = (np.abs(f - bg).max(axis=2, keepdims=True) > 12).astype(np.float32)
    img = img * (1 - mask) + f * mask
    im = Image.fromarray(img.clip(0, 255).astype(np.uint8)).resize((w, h), Image.LANCZOS)
    sign(im)
    im.save(out, quality=90)
    print('->', out)


def sign(im):
    """The project's name on the picture, in a panel as the HUD draws them (ratasim/hud.py): its name in its gradient,
    glowing, a label in the frame, a line beneath."""
    from .. import hud as H
    s = im.height / 800
    name = H.gradient_text('Ratasim', 96 * s)
    sub = 'real micromouse firmware · simulated'
    sf, lf = H.font(22 * s), H.font(16 * s, True)
    pad = int(26 * s)
    bw = int(max(name.width, sf.getlength(sub)) + 2 * pad)
    bh = int(name.height + 12 * s + 2 * pad - 4 * s)
    x0, y0 = int(40 * s), im.height - bh - int(40 * s)
    over = Image.new('RGBA', im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(over)
    for i in range(6, 0, -1):          # the frame's glow
        d.rectangle((x0 - i * 2, y0 - i * 2, x0 + bw + i * 2, y0 + bh + i * 2), outline=H.MAG + (int(10 * (7 - i)),),
                    width=int(2 * s))
    d.rectangle((x0, y0, x0 + bw, y0 + bh), fill=H.PANEL + (225,), outline=H.MAG + (255,), width=max(1, int(2 * s)))
    label = 'SIMULATOR'
    d.rectangle((x0 + 12 * s, y0 - 11 * s, x0 + 24 * s + lf.getlength(label), y0 + 11 * s), fill=H.BG + (255,))
    d.text((x0 + 18 * s, y0 - 10 * s), label, font=lf, fill=H.MAG)
    over.alpha_composite(name, (x0 + pad - int(8 * s), y0 + pad - int(14 * s)))
    d.text((x0 + pad, y0 + pad + name.height - int(14 * s)), sub, font=sf, fill=H.CYAN)
    im.paste(Image.alpha_composite(im.convert('RGBA'), over).convert('RGB'))


def main(argv=None):
    p = argparse.ArgumentParser(prog='ratasim portraits', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('dir', nargs='?', default=os.path.join(paths.REPO, 'docs', 'images'))
    p.add_argument('--only', nargs='+', choices=sorted(ROBOTS), metavar='NAME', help="only these robots' portraits")
    a = p.parse_args(argv)
    os.makedirs(os.path.join(a.dir, 'robots'), exist_ok=True)
    if not a.only:
        maze_picture(os.path.join(a.dir, 'maze.jpg'))
    xml = K.scene_xml(Maze.load(maze_path('oshwdem2026')), with_maze=False, gamusino=True, bulebule=True, nezumibot=True,
                       perenquen=True, fujin=True, futura=True, ukmarsbot=True, miniskybot=True,
                       kerise=True, ratatron2=True, koguma=True, ocelli=True,
                       mmkit=True)
    xml = xml.replace('<texture name="sky" type="skybox" builtin="gradient" rgb1="0.25 0.27 0.3" rgb2="0.05 0.05 0.06"',
                      f'<texture name="sky" type="skybox" builtin="gradient" {SKY}')
    m, d = K.compile(xml.replace('</worldbody>', STUDIO + '</worldbody>', 1))
    bots = {prefix: K.Bot(m, d, prefix) for prefix, *_ in ROBOTS.values()}
    ren, cam = mujoco.Renderer(m, SIZE, SIZE), mujoco.MjvCamera()
    clip = m.vis.map.shadowclip
    for name, (prefix, dist, az, el, *z) in ROBOTS.items():
        if a.only and name not in a.only:
            continue
        m.vis.map.shadowclip = SHADOW_CLIP.get(name, clip)
        for other, bot in bots.items():
            bot.place(0.0 if other == prefix else 5.0, -BEHIND.get(name, 0.0), 1.5708)    # the others away
        for _ in range(600):                                             # settle on the floor
            mujoco.mj_step(m, d)
        cam.lookat[:] = (0.0, 0.004, z[0] if z else 0.012)
        cam.distance, cam.azimuth, cam.elevation = dist, az, el
        ren.update_scene(d, cam)
        out = os.path.join(a.dir, 'robots', f'{name}.jpg')
        Image.fromarray(ren.render()).save(out, quality=90)
        print('->', out)


if __name__ == '__main__':
    main()
