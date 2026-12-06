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

    beam = Beam(2.5)                                # sigma in deg: its emitter's half-intensity angle / 1.18
    beam = Beam(2.5, offsets, fine=0.5)             # and its edges drawn finer
    counts = beam.light(robot_hits, origin, rot, axis_deg, counts_at, cal_cos)
"""
import math

import mujoco
import numpy as np

FAR_MM = 1000.0     # a ray that hits nothing
EDGE_MM = 15.0      # two neighbouring rays' lengths this far apart (and 10 % of the nearer): an edge between them
EDGE_STEPS = 8      # an edge's angle found to its rays' spacing / 2 ** EDGE_STEPS


def sigma_from_half_angle(deg):
    """A Gaussian's sigma from its half-intensity half angle (a datasheet's +-deg at 50 %)."""
    return deg / math.sqrt(2 * math.log(2))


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
        self.rays = tuple((a, math.exp(-0.5 * (a / sigma_deg) ** 2)) for a in offsets)
        self.weight = sum(w for _, w in self.rays)
        self.fine = None
        if fine:        # its fine rays over the same span, each its interval's share of the Gaussian
            lo, hi = min(offsets), max(offsets)
            n = max(1, int(round((hi - lo) / fine)))
            step = (hi - lo) / n
            angles = [lo + step * k for k in range(n + 1)]
            bounds = [a - step / 2 for a in angles] + [hi + step / 2]
            shares = [self._cdf(bounds[k + 1]) - self._cdf(bounds[k]) for k in range(n + 1)]
            self.fine = (angles, bounds, shares, sum(shares))

    def _cdf(self, deg):
        return 0.5 * (1.0 + math.erf(deg / (self.sigma * math.sqrt(2.0))))

    def light(self, hit, origin, rot, axis_deg, counts_at, cal_cos=1.0, cosine=True):
        """The light its receiver reads (in counts_at's units): hit(origin, direction) -> (mm, cos) the first wall
        or post a ray reaches; rot its sensor's frame in the world; axis_deg its axis in that frame (deg from +x,
        counter-clockwise); cal_cos the cosine its calibration's wall had (1: square to it)."""
        a0 = math.radians(axis_deg)
        total = 0.0
        cast = {}
        for spread, w in self.rays:
            a = a0 + math.radians(spread)
            mm, cos = cast[spread] = hit(origin, rot @ np.array([math.cos(a), math.sin(a), 0.0]))
            total += w * counts_at(mm) * (cos / cal_cos if cosine else 1.0)
        if self.fine:
            lengths = [mm for mm, _ in cast.values()]
            if any(_edge(lengths[i], lengths[i + 1]) for i in range(len(lengths) - 1)):
                return self._fine_light(hit, origin, rot, a0, counts_at, cal_cos, cosine, cast)
        return total / self.weight

    def _fine_light(self, hit, origin, rot, a0, counts_at, cal_cos, cosine, done):
        """Its light drawn with its fine rays (those of its rays among them done already), each edge between two of
        them found and its spot split there."""
        angles, bounds, shares, weight = self.fine

        def cast(spread):
            a = a0 + math.radians(spread)
            return hit(origin, rot @ np.array([math.cos(a), math.sin(a), 0.0]))

        hits = [done[a] if a in done else cast(a) for a in angles]
        light = [counts_at(mm) * (cos / cal_cos if cosine else 1.0) for mm, cos in hits]
        total = sum(s * v for s, v in zip(shares, light))
        for i in range(len(hits) - 1):
            mm0, mm1 = hits[i][0], hits[i + 1][0]
            if not _edge(mm0, mm1):
                continue
            lo, hi = angles[i], angles[i + 1]       # the edge between them: which side a ray's length falls on
            cut, near_first = (mm0 + mm1) / 2, mm0 < mm1
            for _ in range(EDGE_STEPS):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if (cast(mid)[0] < cut) == near_first else (lo, mid)
            edge = (lo + hi) / 2
            m = bounds[i + 1]                       # where ray i's interval ends and ray i+1's begins
            if edge >= m:       # ray i+1's interval from m to the edge lies on ray i's side
                total += (self._cdf(edge) - self._cdf(m)) * (light[i] - light[i + 1])
            else:               # ray i's from the edge to m on ray i+1's
                total += (self._cdf(m) - self._cdf(edge)) * (light[i + 1] - light[i])
        return total / weight


class Hits:
    """Rays from a robot's sensors to the walls and posts (WALL_GROUP), its own body left out."""

    def __init__(self, model, data, wall_group, body, far_mm=FAR_MM):
        self.model, self.data, self.body, self.far = model, data, body, far_mm
        self.group = np.zeros(6, np.uint8)
        self.group[wall_group] = 1
        self.geom = np.zeros(1, np.int32)
        self.normal = np.zeros(3)
        try:        # mj_ray gives the face's normal since MuJoCo 3.5
            mujoco.mj_ray(model, data, np.zeros(3), np.array([1.0, 0.0, 0.0]), self.group, 1, body, self.geom,
                          self.normal)
            self.with_normal = True
        except TypeError:
            self.with_normal = False

    def length(self, origin, direction):
        """A ray's length to the first wall or post (mm)."""
        d = mujoco.mj_ray(self.model, self.data, origin, direction, self.group, 1, self.body, self.geom)
        return d / 0.001 if d >= 0 else self.far

    def __call__(self, origin, direction):
        """A ray's length to the first wall or post (mm) and the cosine between it and that face's normal (mj_ray's;
        before MuJoCo 3.5, the box's face it hits found here: the same, bit for bit)."""
        if not self.with_normal:
            return self._box_face(origin, direction)
        d = mujoco.mj_ray(self.model, self.data, origin, direction, self.group, 1, self.body, self.geom, self.normal)
        if d < 0:
            return self.far, 1.0
        n = self.normal
        return d / 0.001, abs(n[0] * direction[0] + n[1] * direction[1] + n[2] * direction[2])

    def _box_face(self, origin, direction):
        d = mujoco.mj_ray(self.model, self.data, origin, direction, self.group, 1, self.body, self.geom)
        if d < 0:
            return self.far, 1.0
        g = self.geom[0]
        rot = self.data.geom_xmat[g].reshape(3, 3)
        local = rot.T @ (origin + direction * d - self.data.geom_xpos[g])
        k = int(np.argmax(np.abs(local) / self.model.geom_size[g]))       # the box's face it hits
        return d / 0.001, abs(float(rot[:, k] @ direction))
