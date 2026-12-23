"""An IR wall sensor's reading, the same model for every robot that uses it (Fujin, ZoroBot3, KOGUMA).

Its emitter lights a spot; what its receiver reads is the light that spot sends back. The spot is a Gaussian across
its axis (its emitter's beam times its receiver's field: the narrower one decides it), drawn as a fan of rays in the
plane of its axis (the edges that matter, a wall's end and a post, are upright; a wall fills the spot's height, and
the floor's share is in its maker's calibration). Each ray's light is what the robot's calibration gives at the
length the ray reaches a wall or a post (counts_at: the inverse of its firmware's conversion, or its maker's table),
times the cosine of its incidence on that face over its calibration's (a matt face returns light as the cosine of
its slant: Lambert), weighted by the Gaussian, summed. A wall's end or a post takes part of the spot; a face at a
slant returns less.

A few rays alone draw a wall's end sweeping across the spot as steps, one ray leaving the wall at a time (with seven
rays 2 deg apart, a side sensor's reading jumps 10 to 80 mm at once as it passes a wall's end): a firmware that
watches its reading's slope, or a threshold, finds the wall's end at one step or the next, as its noise falls. With
fine, where two of its rays straddle an edge (what they reach is far apart), the spot is drawn again with rays that
far apart, each weighed by the Gaussian over its own interval, and the edge's angle is found between the two of them
that straddle it (by bisection): the share of the spot on either side of it is then the Gaussian's, and the reading
changes smoothly as the edge sweeps across, as a real spot's does (within 2.5 mm of 241 rays, at 0.5 deg: the
largest of its changes 0.1 mm of travel apart under 4 mm, theirs 2.3).

    hits = Hits(model, data, body)                  # its robot's rays (body: its own, which they do not see)
    beam = Beam(2.5)                                # sigma in deg: its emitter's half-intensity angle / 1.18
    beam = Beam(2.5, offsets, fine=0.5)             # and its edges drawn finer
    counts = beam.light(hits, site, axis_deg, counts_at, cal_cos)

The rays are cast by ratasim/rays/rays.c (Hits), made with make the first time, as the robots' firmwares are.
"""
import ctypes as C
import functools
import glob
import math
import os
import weakref

import mujoco
import numpy as np

from .fwlib import make
from .model import WALL_GROUP

FAR_MM = 1000.0     # a ray that hits nothing


def sigma_from_half_angle(deg):
    """A Gaussian's sigma from its half-intensity half angle (a datasheet's +-deg at 50 %)."""
    return deg / math.sqrt(2 * math.log(2))


def in_plane(rot, angle):
    """The direction at angle (rad from its +x) in the x-y plane of a frame (its nine numbers, MuJoCo's xmat)."""
    r = rot.tolist()
    c, s = math.cos(angle), math.sin(angle)
    return np.array([r[k] * c + r[k + 1] * s for k in (0, 3, 6)])


class Beam:
    """A sensor's spot as rays across its axis: offsets (deg) and Gaussian weights; fine (deg), its spot drawn again
    with rays this far apart where two of its rays straddle an edge (above)."""

    def __init__(self, sigma_deg, offsets=None, fine=None):
        self.sigma = sigma_deg
        if offsets is None:     # seven rays out to two sigmas
            offsets = [sigma_deg * k / 1.5 for k in (-3, -2, -1, 0, 1, 2, 3)]
        self.offsets = tuple(offsets)
        self.weights = [math.exp(-0.5 * (a / sigma_deg) ** 2) for a in offsets]
        self.weight = sum(self.weights)
        self.fine = ()
        if fine:        # its fine rays over the same span, each its interval's share of the Gaussian
            lo, hi = min(offsets), max(offsets)
            n = max(1, int(round((hi - lo) / fine)))
            step = (hi - lo) / n
            angles = tuple(lo + step * k for k in range(n + 1))
            bounds = [a - step / 2 for a in angles] + [hi + step / 2]
            upto = [self._cdf(b) for b in bounds]       # the Gaussian up to each interval's end
            shares = [b - a for a, b in zip(upto, upto[1:])]
            self.fine, self.fine_weights, self.fine_weight, self.upto = angles, shares, sum(shares), upto[1:]

    def _cdf(self, deg):
        return 0.5 * (1.0 + math.erf(deg / (self.sigma * math.sqrt(2.0))))

    def light(self, hits, site, axis_deg, counts_at, cal_cos=1.0, cosine=True, shift=None):
        """The light its receiver reads (in counts_at's units), from a site of its model (its number); axis_deg its
        axis in that site's frame (deg from +x, counter-clockwise); cal_cos the cosine its calibration's wall had (1:
        square to it); cosine False: a face at a slant returns as much; shift, its origin moved (m, in the world)."""
        axis = math.radians(axis_deg)
        lengths, cosines, edges = hits.spot(site, self.offsets, self.fine, axis, shift)
        weights, weight = (self.weights, self.weight) if edges is None else (self.fine_weights, self.fine_weight)
        light = [counts_at(mm) * (cos / cal_cos if cosine else 1.0) for mm, cos in zip(lengths, cosines)]
        total = sum([w * v for w, v in zip(weights, light)])
        for i, edge in edges or ():         # the spot split there, not halfway between the two rays
            total += (self._cdf(edge) - self.upto[i]) * (light[i] - light[i + 1])
        return total / weight


@functools.cache
def _library():
    folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rays')
    lib = C.CDLL(make(folder, os.path.join(os.path.dirname(folder), 'build', 'librays.so')))
    p, f, i = C.c_void_p, C.c_double, C.c_int
    lib.rays_new.argtypes, lib.rays_new.restype = [i, p, p, f, p], p
    lib.rays_free.argtypes, lib.rays_free.restype = [p], None
    lib.rays_cast.argtypes, lib.rays_cast.restype = [p, p, p, f, p], f
    lib.rays_fan.argtypes = [p, p, p, f, p, i, f, p, p]
    lib.rays_spot.argtypes = [p, p, p, f, p, i, p, i, f, p, p, p]
    return lib


@functools.cache
def _ray_geom():
    """MuJoCo's mju_rayGeom, for rays.c to call."""
    lib, = glob.glob(os.path.join(os.path.dirname(mujoco.__file__), 'libmujoco.so*'))
    return C.cast(C.CDLL(lib).mju_rayGeom, C.c_void_p).value


class _Movers(C.Structure):
    """rays.c's movers."""
    _fields_ = [('n', C.c_int), *((k, C.c_void_p) for k in ('geom', 'type', 'size', 'reach', 'pos', 'rot', 'ray'))]


class Hits:
    """Rays from a robot's sensors to the maze's walls and posts and to a hand over them (WALL_GROUP), its own body
    left out: each one's length (mm; far_mm: it reaches nothing) and the cosine between it and the face it meets.
    MuJoCo's mj_ray says the same, bit for bit, in twenty times the time."""
    SQUARE_M = 0.06         # rays.c's grid
    SHAPES = [getattr(mujoco.mjtGeom, f'mjGEOM_{k}') for k in ('PLANE', 'SPHERE', 'CAPSULE', 'ELLIPSOID', 'CYLINDER', 'BOX')]

    def __init__(self, model, data, body, far_mm=FAR_MM):
        self.data, self.far = data, far_mm
        seen = (model.geom_group == WALL_GROUP) & (model.geom_bodyid != body)
        upright = np.all(model.geom_quat == (1.0, 0.0, 0.0, 0.0), axis=1)
        walls = seen & (model.geom_bodyid == 0) & (model.geom_type == mujoco.mjtGeom.mjGEOM_BOX) & upright
        moving = np.flatnonzero(seen & ~walls).astype(np.int32)
        if not np.isin(model.geom_type[moving], self.SHAPES).all():
            raise ValueError(f'a mesh in geom group {WALL_GROUP}, the one the IR sensors see: give it a simple shape '
                             'there (box, cylinder, capsule...), and the mesh another group')
        pos, half = (np.ascontiguousarray(a[walls]) for a in (model.geom_pos, model.geom_size))
        arrays = (moving, model.geom_type, model.geom_size, model.geom_rbound, data.geom_xpos, data.geom_xmat)
        self._kept = model, arrays      # (rays.c reads them)
        lib = _library()
        self.rays = lib.rays_new(len(pos), pos.ctypes.data, half.ctypes.data, self.SQUARE_M,
                                 C.byref(_Movers(len(moving), *(a.ctypes.data for a in arrays), _ray_geom())))
        weakref.finalize(self, lib.rays_free, self.rays)
        self._cast, self._fan, self._spot = lib.rays_cast, lib.rays_fan, lib.rays_spot
        self._site_pos, self._site_rot = data.site_xpos.ctypes.data, data.site_xmat.ctypes.data
        self._origin = (C.c_double * 3)()
        self._arrays = {}       # by a spot's angles: them, its lengths, its cosines and its edges as C arrays

    def __call__(self, origin, direction):
        """One ray, from anywhere (m, in the world): its length (mm) and its cosine."""
        o, v = ((C.c_double * 3)(*a) for a in (origin, direction))
        cos = C.c_double()
        return self._cast(self.rays, o, v, self.far, C.byref(cos)), cos.value

    def _of(self, degs, fine=()):
        if (degs, fine) not in self._arrays:
            room = C.c_double * max(len(degs), len(fine))
            self._arrays[degs, fine] = room(*degs), room(*fine), room(), room(), room()
        return self._arrays[degs, fine]

    def _from(self, site, shift):
        """A site's position (moved by shift) and its frame, for rays.c."""
        if shift is None:
            return self._site_pos + 24 * site, self._site_rot + 72 * site
        self._origin[:] = [a + b for a, b in zip(self.data.site_xpos[site].tolist(), shift)]
        return self._origin, self._site_rot + 72 * site

    def fan(self, site, degs, axis=0.0, shift=None):
        """Rays from a site of its model (its number) in its x-y plane, at these angles (a tuple, deg from its +x,
        counter-clockwise) from axis (rad), shift moving their origin (m, in the world): their lengths (mm) and their
        cosines."""
        angles, _, mm, cos, _ = self._of(degs)
        self._fan(self.rays, *self._from(site, shift), axis, angles, len(degs), self.far, mm, cos)
        return mm[:], cos[:]

    def spot(self, site, degs, fine=(), axis=0.0, shift=None):
        """A fan's lengths and cosines, and None; or, if two of its rays straddle an edge (a wall's end, a post's
        side: their lengths are far apart), those of the fan of the fine angles instead, and its edges: [(i, the angle
        in deg of the one between its ray i and the next)]."""
        n, m = len(degs), len(fine)
        angles, finer, mm, cos, edge = self._of(degs, fine)
        if self._spot(self.rays, *self._from(site, shift), axis, angles, n, finer, m, self.far, mm, cos, edge):
            return mm[:m], cos[:m], [(i, a) for i, a in enumerate(edge[:m]) if a == a]
        return mm[:n], cos[:n], None
