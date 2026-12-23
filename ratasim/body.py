"""A robot's body in the maze, as every robot has it: put down in a cell, lifted, a hand over its sensors, its sensors'
rays, its pose, its touches.

MazeBody is what the robots' classes (ratasim/ROBOT/robot.py) share of ratasim/contract.py's Robot, set by a few
constants of each robot. A robot's __init__ calls _load with its scene, which finds its parts there by their names
(ratasim/starter/model.py has them all), and sets fw, its firmware. What a robot does otherwise is its own method (its
runner, its makers' start), which may call these.
"""
import math

import mujoco

from .hand import Hand
from .ir import Hits, in_plane
from .model import MM, WALL_GROUP
from .start import back_mm, cell_pose


class MazeBody:
    IR_SENSORS = {}         # its IR sensors by name: a tuple with ...
    IR_AXIS = 2             # ... where they look (deg from its +x, counter-clockwise) at this index
    START_BACK_MM = 0.0     # put down, its origin this far behind the cell's centre (or as --start says)
    START_Z_M = None        # put down, its free joint this high (m); None: it is not put down, it starts as built
    LIFT_M = 0.08           # lifted this high over where it stands
    COVER_MS = 300          # a hand over its sensors this long, unless said
    HAND_MM = 30.0          # ... and this far from them
    IR_FAR_MM = 1000.0      # what a ray that reaches nothing says
    IR_SPREAD_DEG = 0.0     # spot_mm's outer rays, this far off its axis

    def _load(self, maze, xml):
        """Its scene, and its parts in it: its body, its free joint and its wheels' ('wheel_l' ...: l, r, and l2 and r2
        if it has four; their angles start at 0) as places in MuJoCo's qpos and qvel, its motors (act), its IR
        sensors' sites, its hulls (its collision geoms, 'hull' ...: a wall touching one is a touch), its sensors'
        rays (hits), a hand."""
        self.maze = maze
        self.model = m = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(m)
        self.body = m.body('robot').id
        self.free_qpos, self.free_dof = m.joint('robot').qposadr[0], m.joint('robot').dofadr[0]
        wheels = [j for j in (m.joint(i) for i in range(m.njnt)) if j.name.startswith('wheel_')]
        self.wheel_qpos = {j.name[len('wheel_'):]: j.qposadr[0] for j in wheels}
        self.wheel_dof = {j.name[len('wheel_'):]: j.dofadr[0] for j in wheels}
        self.act = {s: m.actuator(f'motor_{s}').id for s in 'lr'}
        self.sites = {n: m.site(f'ir_{n}').id for n in self.IR_SENSORS}
        self.hulls = {i for i in range(m.ngeom) if m.geom(i).name.startswith('hull')}
        self.hits = Hits(m, self.data, self.body, self.IR_FAR_MM)
        self.hand = Hand(m, self.data) if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'hand') >= 0 else None
        self.lifted = None          # the pose it is held at
        mujoco.mj_forward(m, self.data)

    def put_down(self, cell=(0, 0), heading_deg=0.0):
        """Down in a cell, facing heading_deg (0 north, positive to the left), still: its origin START_BACK_MM behind
        the cell's centre, or where --start says (ratasim/start.py)."""
        if self.START_Z_M is None:
            raise ValueError(f'{type(self).__name__} is not put down: it starts where its model has it')
        q = self.data.qpos
        a = self.free_qpos
        x, y = cell_pose(cell, heading_deg, back_mm(self.model, self.data, self.body, self.START_BACK_MM))
        q[a:a + 3] = (x * MM, y * MM, self.START_Z_M)
        h = math.radians(heading_deg) / 2
        q[a + 3:a + 7] = (math.cos(h), 0, 0, math.sin(h))
        self.data.qvel[self.free_dof:self.free_dof + 6] = 0
        self.lifted = None
        mujoco.mj_forward(self.model, self.data)

    def lift(self):
        """Held LIFT_M over where it stands (its wheels free) until put down."""
        q = self.data.qpos[self.free_qpos:self.free_qpos + 7].copy()
        q[2] += self.LIFT_M
        self.lifted = q

    def cover(self, sensors, ms=None):
        """A hand in front of these sensors for ms (ratasim/hand.py), COVER_MS unless said."""
        self.hand.sensors, self.hand.until = tuple(sensors), self.fw.time_ms() + (self.COVER_MS if ms is None else ms)

    def hand_rays(self):
        """The rays the hand is put across: its covered sensors'."""
        return [self.sensor_ray(n) for n in self.hand.sensors]

    def _look(self, t):
        """Its sensors where they are now (after the last step), and the hand over them, or away once its time is up."""
        if self.hand.sensors:
            if t < self.hand.until:
                self.hand.cover(self.hand_rays(), self.HAND_MM)
            else:
                self.hand.sensors = ()
                self.hand.away()
        mujoco.mj_kinematics(self.model, self.data)

    def _step(self):
        """One step of the physics (its model's timestep); held up, it stays there."""
        if self.lifted is not None:
            self.data.qpos[self.free_qpos:self.free_qpos + 7] = self.lifted
            self.data.qvel[self.free_dof:self.free_dof + 6] = 0
        mujoco.mj_step(self.model, self.data)

    def sensor_ray(self, name):
        """A sensor's origin and direction in the world."""
        site = self.sites[name]
        a = math.radians(self.IR_SENSORS[name][self.IR_AXIS])
        return self.data.site_xpos[site].copy(), in_plane(self.data.site_xmat[site], a)

    def spot_mm(self, name, offset=0.0):
        """How far a triangulation sensor (Sharp's) sees: three rays across its spot, their lengths' harmonic mean (its
        light comes from all of it, more from the nearest), offset (mm) added to each."""
        deg = self.IR_SENSORS[name][self.IR_AXIS]
        lengths, _ = self.hits.fan(self.sites[name], (deg - self.IR_SPREAD_DEG, deg, deg + self.IR_SPREAD_DEG))
        return 3.0 / sum(1.0 / max(min(mm + offset, self.IR_FAR_MM), 1.0) for mm in lengths)

    def pose(self):
        """(x mm, y mm, heading deg: 0 north, positive to the left)."""
        q = self.data.qpos[self.free_qpos:self.free_qpos + 7]
        w, x_, y_, z = q[3], q[4], q[5], q[6]
        yaw = math.degrees(math.atan2(2 * (w * z + x_ * y_), 1 - 2 * (y_ * y_ + z * z)))
        return q[0] / MM, q[1] / MM, yaw

    def crashed(self):
        """The wall (its geom's name) one of its hulls touches, or None."""
        m, d = self.model, self.data
        for i in range(d.ncon):
            c = d.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.hulls and m.geom_group[b] == WALL_GROUP:
                    return m.geom(b).name or 'wall'
        return None
