"""The MMkit measured from its one photo (external/ported-micromouse/doc/MMKit-micromouse.jpg: 960 x 640, a Canon EOS
600D at 42 mm, taken from above at an angle): its camera solved, then points of the photo back-projected onto planes
of known height, each with its error.

    python -m ratasim.mmkit.photo            its camera and the table of measurements (config.py quotes them)

Its camera: a pinhole at the photo's centre, its focal length from its EXIF (42 mm over its sensor's 22.3 to 23 mm
across 960 px: 1780 +- 30 px), its pose fitted by least squares to what is known of the robot:
- its right wheel's hub face, an ellipse in the photo (its outline at grey level 80 in the box (455, 470)-(610, 585),
  a direct least squares fit: 0.4 px rms off it), a circle in the plane of its wheel, on its axle (15.44 mm up: its
  wheels' 30.9 mm, from its firmware's steps a metre). Its radius from its tyre's: its tyre's outline 88.5 px out
  along the ellipse's long axis where its hub's is 71.9 (+- 2 px); its face 5 +- 1.5 mm outside its tyre's middle
  (its tyre 9 mm wide, three O-rings), its tyres' middles its track (88.9 mm, from its steps a turn) apart;
- its brackets' four nuts (their washers' centres), a rectangle centred under its axle (its brackets hold its
  steppers by their faces, one each side, the same part).
The rest follows: its pose, its nuts' rectangle and height, its hub's offset. Every measurement's error is the spread
of a Monte Carlo over all of that (the photo's points +- 1 to 1.5 px, the focal length, the hub's radius and offset)
and over the height each point is assumed at.
"""
import math
import os
import sys

import numpy as np

from . import config as M

PHOTO = os.path.join(M.PORTED_DIR, 'doc', 'MMKit-micromouse.jpg')
W, H = 960, 640
F_EXIF, F_SD = 1780.0, 30.0
HUB = (537.3, 527.2, 71.9, 22.1, 144.1)     # its hub face's ellipse: centre (px), semi-axes (px), angle (deg)
HUB_SD = (0.5, 0.5, 0.5, 0.5, 0.5)
HUB_R, HUB_R_SD = M.WHEEL_RADIUS_MM * 71.9 / 88.5, 0.4
HUB_OUT, HUB_OUT_SD = 5.0, 1.5              # its hub face outside its tyre's middle (mm)
NUTS = {'rl': (196.0, 240.0), 'fl': (380.0, 130.0), 'rr': (419.4, 571.9), 'fr': (614.4, 446.9)}
NUT_SD = 1.0

# What is measured: name -> ([(u, v) px ...], z mm, its sd, what it is). Its board's edges: where its green meets the
# floor (the first of three green pixels in a row, scanning from outside), at its top face.
POINTS = {
    'tail': ([(196.5, 320), (247.5, 400), (260.5, 420), (287.5, 460), (300.5, 480), (328.5, 520), (340.5, 540),
              (355.5, 560)], 5.0, 1.0, 'its board\'s tail edge'),
    'side': ([(692.5, 450), (668.5, 465), (739.5, 420)], 5.0, 1.0, 'its board\'s right edge, beside its battery'),
    'nose': ([(795.5, 345), (799.5, 330), (801.5, 315), (802.5, 300), (801.5, 285)], 5.0, 1.0,
             'its board\'s right front corner'),
    'RF tip': ([(786.0, 362.0)], 10.0, 1.5, 'its right front sensor: the middle of its sleeve\'s open end'),
    'RF back': ([(738.0, 374.0)], 10.0, 1.5, 'the middle of its sleeve\'s back end'),
    'RD tip': ([(799.0, 268.0)], 10.0, 1.5, 'its right diagonal sensor: its emitter\'s dome'),
    'RD back': ([(758.0, 258.0)], 10.0, 1.5, 'the back of its sleeve'),
    'LF middle': ([(520.0, 35.0)], 10.0, 1.5, 'its left front sensor (half hidden): its sleeve\'s middle'),
    'red LED': ([(658.0, 437.0)], 9.0, 1.5, 'its red 5 mm LED\'s dome'),
    'green LED': ([(555.0, 380.0)], 9.0, 1.5, 'its green 5 mm LED\'s dome'),
    'upper cells': ([(561.9, 39.5), (721.1, 229.8)], 30.0, 2.5, 'its top cells\' far one: its ends\' middles'),
    'lower cells': ([(485.4, 84.7), (641.1, 279.8)], 30.0, 2.5, 'its top cells\' near one: its ends\' middles'),
}
POINT_SD = 1.5


def rotation(rv):
    """A rotation vector's matrix (Rodrigues)."""
    t = float(np.linalg.norm(rv))
    if t < 1e-12:
        return np.eye(3)
    k = rv / t
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def project(p, cam):
    """Robot-frame points (mm) to the photo's pixels; cam: rotation vector, camera centre (mm), focal length (px)."""
    q = (np.atleast_2d(p) - cam[3:6]) @ rotation(cam[:3]).T
    return np.column_stack([cam[6] * q[:, 0] / q[:, 2] + W / 2, cam[6] * q[:, 1] / q[:, 2] + H / 2])


def backproject(u, v, z, cam):
    """A pixel's ray met with the plane z (mm): its (x, y, z)."""
    d = rotation(cam[:3]).T @ np.array([(u - W / 2) / cam[6], (v - H / 2) / cam[6], 1.0])
    return cam[3:6] + (z - cam[5]) / d[2] * d


def _ellipse_pts(e, n=48):
    cx, cy, a, b, ang = e
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    r = math.radians(ang)
    return np.column_stack([cx + a * np.cos(t) * math.cos(r) - b * np.sin(t) * math.sin(r),
                            cy + a * np.cos(t) * math.sin(r) + b * np.sin(t) * math.cos(r)])


def _residuals(x, hub, hub_r, hub_x, nuts, f0):
    cam, (a, b, zn, xh) = x[:7], x[7:11]
    t = np.linspace(0, 2 * np.pi, 240, endpoint=False)
    circle = np.column_stack([np.full_like(t, xh), hub_r * np.cos(t), M.WHEEL_RADIUS_MM + hub_r * np.sin(t)])
    proj = project(circle, cam)
    obs = _ellipse_pts(hub)
    d = np.hypot(proj[None, :, 0] - obs[:, None, 0], proj[None, :, 1] - obs[:, None, 1]).min(axis=1)
    where = {'rl': (-a, -b), 'fl': (-a, b), 'rr': (a, -b), 'fr': (a, b)}
    n = [project(np.array([*where[k], zn]), cam)[0] - np.array(nuts[k]) for k in ('rl', 'fl', 'rr', 'fr')]
    return np.concatenate([d, np.ravel(n), [(cam[6] - f0) / F_SD, (xh - hub_x) / HUB_OUT_SD]])


def _lm(fun, x, iters=60):
    """Levenberg-Marquardt with a numerical Jacobian."""
    lam = 1e-3
    r = fun(x)
    for _ in range(iters):
        J = np.empty((r.size, x.size))
        for j in range(x.size):
            h = 1e-6 * max(1.0, abs(x[j]))
            xp = x.copy()
            xp[j] += h
            J[:, j] = (fun(xp) - r) / h
        A, g = J.T @ J, J.T @ r
        while True:
            step = np.linalg.solve(A + lam * np.diag(np.diag(A)), -g)
            r2 = fun(x + step)
            if r2 @ r2 < r @ r:
                x, r, lam = x + step, r2, lam / 3
                break
            lam *= 4
            if lam > 1e8:
                return x, r
        if np.linalg.norm(step) < 1e-7:
            break
    return x, r


def _homography(src, dst):
    A = []
    for (X, Y), (u, v) in zip(src, dst):
        A += [[-X, -Y, -1, 0, 0, 0, u * X, u * Y, u], [0, 0, 0, -X, -Y, -1, v * X, v * Y, v]]
    return np.linalg.svd(np.array(A))[2][-1].reshape(3, 3)


def _start(a=35.0, b=18.0, zn=8.0, f=F_EXIF):
    """A first guess: its nuts as a rectangle a x b at height zn, its pose from their homography."""
    src = [(-a, -b), (-a, b), (a, -b), (a, b)]
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1]])
    h = np.linalg.solve(K, _homography(src, [NUTS[k] for k in ('rl', 'fl', 'rr', 'fr')]))
    lam = 1 / np.linalg.norm(h[:, 0])
    lam = -lam if (lam * h[:, 2])[2] < 0 else lam
    r1, r2, t = lam * h[:, 0], lam * h[:, 1], lam * h[:, 2]
    U, _, Vt = np.linalg.svd(np.column_stack([r1, r2, np.cross(r1, r2)]))
    R = U @ Vt
    c = -R.T @ t + np.array([0, 0, zn])
    w = (R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1])
    s, co = np.linalg.norm(w) / 2, (np.trace(R) - 1) / 2
    rv = np.array(w) / (2 * s) * math.atan2(s, co) if s > 1e-12 else np.zeros(3)
    return np.r_[rv, c, f, a, b, zn, M.TRACK_MM / 2 + HUB_OUT]


def solve(hub=HUB, hub_r=HUB_R, hub_x=M.TRACK_MM / 2 + HUB_OUT, nuts=NUTS, f0=F_EXIF, x0=None):
    """Its camera and its nuts: (camera, (a, b, z, hub x)), and its residuals (px)."""
    fun = lambda x: _residuals(x, hub, hub_r, hub_x, nuts, f0)
    if x0 is None:
        best = None
        for a in (30.0, 40.0):
            for b in (12.0, 22.0):
                x, r = _lm(fun, _start(a, b))
                if best is None or r @ r < best[1] @ best[1]:
                    best = (x, r)
        x, r = best
    else:
        x, r = _lm(fun, x0, iters=25)
    return x, r


def measure(n=150, seed=1):
    """Each point's (x, y) mean and spread (mm) over n Monte Carlo draws; and the camera solved once."""
    rng = np.random.default_rng(seed)
    x0, r0 = solve()
    draws = {k: [] for k in POINTS}
    draws['nuts'] = []
    for _ in range(n):
        hub = tuple(np.array(HUB) + rng.normal(0, HUB_SD))
        nuts = {k: tuple(np.array(v) + rng.normal(0, NUT_SD, 2)) for k, v in NUTS.items()}
        x, _ = solve(hub, HUB_R + rng.normal(0, HUB_R_SD), M.TRACK_MM / 2 + HUB_OUT + rng.normal(0, HUB_OUT_SD),
                     nuts, F_EXIF + rng.normal(0, F_SD), x0=x0)
        draws['nuts'].append(x[7:10])
        for k, (pix, z, zsd, _) in POINTS.items():
            zz = z + rng.normal(0, zsd)
            draws[k].append([backproject(u + rng.normal(0, POINT_SD), v + rng.normal(0, POINT_SD), zz, x[:7])[:2]
                             for u, v in pix])
    return x0, r0, {k: np.array(v) for k, v in draws.items()}


def main(argv=None):
    x, r, d = measure()
    cam = x[:7]
    R = rotation(cam[:3])
    down = math.degrees(math.asin(-R[2][2]))
    print(f'its camera: at ({cam[3]:.0f}, {cam[4]:.0f}, {cam[5]:.0f}) mm, looking {down:.1f} '
          f'deg down, its focal length {cam[6]:.0f} px; its hub ellipse {np.sqrt(np.mean(r[:48] ** 2)):.2f} px rms, '
          f'its nuts {np.sqrt(np.mean(r[48:56] ** 2)):.2f} px rms')
    nm, ns = d['nuts'].mean(0), d['nuts'].std(0)
    print(f'its nuts: x +-{nm[0]:.1f} ({ns[0]:.1f}), y +-{nm[1]:.1f} ({ns[1]:.1f}), z {nm[2]:.1f} ({ns[2]:.1f})')
    for k, (pix, z, zsd, what) in POINTS.items():
        m, s = d[k].mean(0), d[k].std(0)
        pts = ', '.join(f'({a:.1f} +-{sa:.1f}, {b:.1f} +-{sb:.1f})' for (a, b), (sa, sb) in zip(m, s))
        print(f'{k:12s} z {z:4.1f} +-{zsd}: {pts}   {what}')
    tail = d['tail'][:, :, 1].mean(1)
    side = d['side'][:, :, 0].mean(1)
    print(f'its tail: y {tail.mean():.2f} +-{tail.std():.2f}; its sides: x +-{side.mean():.2f} +-{side.std():.2f}')
    for s in ('RF', 'RD'):
        v = d[f'{s} tip'][:, 0] - d[f'{s} back'][:, 0]
        a = np.degrees(np.arctan2(v[:, 1], v[:, 0]))
        print(f'{s} axis: {a.mean():.0f} +-{a.std():.0f} deg from +x (its sleeve\'s ends\' middles)')
    print('(its fronts\' axes: their sleeves\' outlines fit as well from 64 to 80 deg; config.py says which it takes)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
