"""A robot's body in the maze, as every robot has it: put down in a cell, lifted, a hand over its sensors, its sensors'
rays, its pose, its touches.

MazeBody is what the robots' classes (ratasim/ROBOT/robot.py) share of ratasim/contract.py's Robot, set by a few
constants of each robot. A robot's __init__ sets what these methods use: model, data, body, free_qpos and free_dof
(its free joint's), hulls (its collision geoms' ids: a wall touching one is a touch), sites (its IR sensors' sites by
name), hand (ratasim/hand.py), fw, and lifted (None: on the floor). What a robot does otherwise is its own method
(its runner, its makers' start), which may call these.
"""
import math

import mujoco
import numpy as np

from .model import MM, WALL_GROUP
from .start import back_mm, cell_pose


class MazeBody:
    IR_SENSORS = {}         # its IR sensors by name: a tuple with ...
    IR_AXIS = 2             # ... where they look (deg from its +x, counter-clockwise) at this index
    START_BACK_MM = 0.0     # put down, its origin this far behind the cell's centre (or as --start says)
    START_Z_M = None        # put down, its free joint this high (m); None: it is not put down, it starts as built
    LIFT_M = 0.08           # lifted this high over where it stands
    COVER_MS = 300          # a hand over its sensors this long, unless said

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

    def sensor_ray(self, name):
        """A sensor's origin and direction in the world."""
        deg = math.radians(self.IR_SENSORS[name][self.IR_AXIS])
        sid = self.sites[name]
        rot = self.data.site_xmat[sid].reshape(3, 3)
        return self.data.site_xpos[sid].copy(), rot @ np.array([math.cos(deg), math.sin(deg), 0.0])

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
