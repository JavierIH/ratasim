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
import math
import os
import weakref

import mujoco
import numpy as np

from .fwlib import make
from .model import MM, WALL_GROUP

FAR_MM = 1000.0     # a ray that hits nothing
EDGE_MM = 15.0      # two neighbouring rays' lengths this far apart (and 10 % of the nearer): an edge between them
EDGE_STEPS = 8      # an edge's angle found to its rays' spacing / 2 ** EDGE_STEPS


def sigma_from_half_angle(deg):
    """A Gaussian's sigma from its half-intensity half angle (a datasheet's +-deg at 50 %)."""
    return deg / math.sqrt(2 * math.log(2))


def in_plane(rot, angle):
    """The direction at angle (rad from its +x) in the x-y plane of a frame (its nine numbers, MuJoCo's xmat)."""
    r = rot.tolist()
    c, s = math.cos(angle), math.sin(angle)
    return np.array([r[k] * c + r[k + 1] * s for k in (0, 3, 6)])


def _edge(mm0, mm1):
    """Two neighbouring rays' lengths: is there an edge between them (a wall's end, a post's side)?"""
    return abs(mm0 - mm1) >= max(EDGE_MM, 0.1 * min(mm0, mm1))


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
        self.fine = None
        if fine:        # its fine rays over the same span, each its interval's share of the Gaussian
            lo, hi = min(offsets), max(offsets)
            n = max(1, int(round((hi - lo) / fine)))
            step = (hi - lo) / n
            angles = tuple(lo + step * k for k in range(n + 1))
            bounds = [a - step / 2 for a in angles] + [hi + step / 2]
            shares = [self._cdf(bounds[k + 1]) - self._cdf(bounds[k]) for k in range(n + 1)]
            self.fine = (angles, bounds, shares, sum(shares))

    def _cdf(self, deg):
        return 0.5 * (1.0 + math.erf(deg / (self.sigma * math.sqrt(2.0))))

    def light(self, hits, site, axis_deg, counts_at, cal_cos=1.0, cosine=True, shift=None):
        """The light its receiver reads (in counts_at's units), from a site of its model (its number); axis_deg its
        axis in that site's frame (deg from +x, counter-clockwise); cal_cos the cosine its calibration's wall had (1:
        square to it); cosine False: a face at a slant returns as much; shift, its origin moved (m, in the world)."""
        axis = math.radians(axis_deg)
        lengths, cosines = hits.fan(site, self.offsets, axis, shift)
        if self.fine and any(_edge(a, b) for a, b in zip(lengths, lengths[1:])):
            return self._fine_light(hits, site, axis, counts_at, cal_cos, cosine, shift)
        total = 0.0
        for w, mm, cos in zip(self.weights, lengths, cosines):
            total += w * counts_at(mm) * (cos / cal_cos if cosine else 1.0)
        return total / self.weight

    def _fine_light(self, hits, site, axis, counts_at, cal_cos, cosine, shift):
        """Its light drawn with its fine rays, each edge between two of them found and its spot split there."""
        angles, bounds, shares, weight = self.fine
        lengths, cosines = hits.fan(site, angles, axis, shift)
        light = [counts_at(mm) * (cos / cal_cos if cosine else 1.0) for mm, cos in zip(lengths, cosines)]
        total = sum(s * v for s, v in zip(shares, light))
        for i, (mm0, mm1) in enumerate(zip(lengths, lengths[1:])):
            if not _edge(mm0, mm1):
                continue
            edge = hits.edge(site, angles[i], angles[i + 1], (mm0 + mm1) / 2, mm0 < mm1, axis, shift)
            m = bounds[i + 1]                       # where ray i's interval ends and ray i+1's begins
            if edge >= m:       # ray i+1's interval from m to the edge lies on ray i's side
                total += (self._cdf(edge) - self._cdf(m)) * (light[i] - light[i + 1])
            else:               # ray i's from the edge to m on ray i+1's
                total += (self._cdf(m) - self._cdf(edge)) * (light[i + 1] - light[i])
        return total / weight


@functools.cache
def _library():
    folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rays')
    lib = C.CDLL(make(folder, os.path.join(os.path.dirname(folder), 'build', 'librays.so')))
    p, f, i = C.c_void_p, C.c_double, C.c_int
    lib.rays_new.argtypes, lib.rays_new.restype = [i, p, p, f, i, p, p, p], p
    lib.rays_free.argtypes, lib.rays_free.restype = [p], None
    lib.rays_cast.argtypes = [p, p, p, p, p]
    lib.rays_fan.argtypes = [p, p, p, f, p, i, f, p, p]
    lib.rays_edge.argtypes, lib.rays_edge.restype = [p, p, p, f, f, f, f, i, f, i], f
    return lib


class Hits:
    """Rays from a robot's sensors to the maze's walls and posts and to a hand over them (WALL_GROUP), its own body
    left out: each one's length (mm; far_mm: it reaches nothing) and the cosine between it and the face it meets.
    MuJoCo's mj_ray says the same, bit for bit, in twenty times the time; the rays that may meet something that moves
    (the hand) are its."""
    SQUARE_M = 0.06         # rays.c's grid

    def __init__(self, model, data, body, far_mm=FAR_MM):
        self.model, self.data, self.body, self.far = model, data, body, far_mm
        self.group = np.zeros(6, np.uint8)
        self.group[WALL_GROUP] = 1
        self.geom, self.normal = np.zeros(1, np.int32), np.zeros(3)     # mj_ray's
        seen = (model.geom_group == WALL_GROUP) & (model.geom_bodyid != body)
        upright = np.all(model.geom_quat == (1.0, 0.0, 0.0, 0.0), axis=1)
        walls = seen & (model.geom_bodyid == 0) & (model.geom_type == mujoco.mjtGeom.mjGEOM_BOX) & upright
        pos, half = (np.ascontiguousarray(a[walls]) for a in (model.geom_pos, model.geom_size))
        moving = np.flatnonzero(seen & ~walls).astype(np.int32)
        reach = np.ascontiguousarray(model.geom_rbound[moving])
        self.lib = _library()
        self.rays = self.lib.rays_new(len(pos), pos.ctypes.data, half.ctypes.data, self.SQUARE_M, len(moving),
                                      moving.ctypes.data, reach.ctypes.data, data.geom_xpos.ctypes.data)
        weakref.finalize(self, self.lib.rays_free, self.rays)
        self._site_pos, self._site_rot = data.site_xpos.ctypes.data, data.site_xmat.ctypes.data
        self._origin = (C.c_double * 3)()
        self._out = {}      # by a fan's angles: them, its lengths and its cosines as C arrays

    def __call__(self, origin, direction):
        """One ray, from anywhere (m, in the world): its length (mm) and its cosine."""
        o, v = ((C.c_double * 3)(*a) for a in (origin, direction))
        length, cos = C.c_double(), C.c_double()
        if self.lib.rays_cast(self.rays, o, v, C.byref(length), C.byref(cos)):
            return self._ask(origin, direction)
        return (length.value / MM, cos.value) if length.value >= 0 else (self.far, 1.0)

    def _ask(self, origin, direction):
        """MuJoCo's answer."""
        v = direction
        d = mujoco.mj_ray(self.model, self.data, origin, v, self.group, 1, self.body, self.geom, self.normal)
        if d < 0:
            return self.far, 1.0
        n = self.normal
        return d / MM, abs(n[0] * v[0] + n[1] * v[1] + n[2] * v[2])

    def _from(self, site, shift):
        """A site's position (moved by shift) and its frame, as addresses."""
        if shift is None:
            return self._site_pos + 24 * site, self._site_rot + 72 * site
        self._origin[:] = [a + b for a, b in zip(self.data.site_xpos[site].tolist(), shift)]
        return C.addressof(self._origin), self._site_rot + 72 * site

    def _ask_at(self, site, angle, shift):
        origin = self.data.site_xpos[site]
        return self._ask(origin if shift is None else origin + shift, in_plane(self.data.site_xmat[site], angle))

    def fan(self, site, degs, axis=0.0, shift=None):
        """Rays from a site of its model (its number) in its x-y plane, at these angles (a tuple, deg from its +x,
        counter-clockwise) from axis (rad), shift moving their origin: their lengths (mm) and their cosines."""
        n = len(degs)
        if degs not in self._out:
            self._out[degs] = (C.c_double * n)(*degs), (C.c_double * n)(), (C.c_double * n)()
        angles, mm, cos = self._out[degs]
        if self.lib.rays_fan(self.rays, *self._from(site, shift), axis, angles, n, self.far, mm, cos):
            return tuple(zip(*(self._ask_at(site, axis + math.radians(d), shift) for d in degs)))
        return mm[:], cos[:]

    def edge(self, site, lo, hi, cut, near_first, axis=0.0, shift=None):
        """The angle (deg) between lo and hi, two of a fan's, where its rays' lengths pass cut (mm): under it at lo if
        near_first."""
        edge = self.lib.rays_edge(self.rays, *self._from(site, shift), axis, lo, hi, cut, near_first, self.far, EDGE_STEPS)
        if edge == edge:
            return edge
        for _ in range(EDGE_STEPS):         # (NaN: a hand in the way)
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if (self._ask_at(site, axis + math.radians(mid), shift)[0] < cut) == near_first else (lo, mid)
        return (lo + hi) / 2
