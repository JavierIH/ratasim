"""A robot's run as it went: every runner's --trace NPZ writes, every 10 simulated ms (nothing on screen), its pose
and its joints (their qpos: the scenes that put several runs together, ratasim/scenes/maze_race.py), and its signals:

    ctrl        each actuator's control (its motors' torque at the wheel, N m; its fan's ...), by actuator name
    wheels      each hinge's speed (rad/s: its wheels'), by joint name
    gyro_dps    its turn rate (deg/s, positive to the left), as a perfect gyro would read it
    ir_mm       each IR sensor's distance to a wall along its axis (mm, one ray, no noise), by its name
    fw          what its robot class gives of its firmware's side (signals(): duty, encoder counts ...), if it does

    ratasim fujin --headless --trace fujin.npz
    ratasim trace fujin.npz fujin.csv          # all of it as a table, one row each 10 ms
"""
import math
import sys

import mujoco
import numpy as np

SIZES = {0: 7, 1: 4, 2: 1, 3: 1}        # a free joint's qpos, a ball's, a slide's, a hinge's


class Tracer:
    """What --trace makes in place of a window or a video (the same calls: maybe_frame(), close(), .status, .clock).
    The robot: .model, .data, .pose() (mm, deg) and .fw.time_ms()."""

    def __init__(self, robot, path, every_ms=10):
        self.r, self.path, self.every = robot, path, every_ms
        m = robot.model
        self.joints = [(m.joint(i).name, int(m.jnt_qposadr[i]), SIZES[int(m.jnt_type[i])])
                       for i in range(m.njnt) if m.joint(i).name]
        self.t, self.pose, self.qpos = [], [], []
        self.actuators = [m.actuator(i).name or f'actuator{i}' for i in range(m.nu)]
        self.hinges = [(m.joint(i).name, int(m.jnt_dofadr[i])) for i in range(m.njnt)
                       if m.joint(i).name and int(m.jnt_type[i]) == 3]
        self.irs = list(getattr(robot, 'IR_SENSORS', {})) if hasattr(robot, 'sensor_ray') else []
        self.ctrl, self.wheels, self.gyro, self.ir, self.fw = [], [], [], [], []
        self.fw_names = None
        self._group = np.zeros(6, np.uint8)
        from .model import WALL_GROUP
        self._group[WALL_GROUP] = 1
        self._geom = np.zeros(1, np.int32)
        self.next_ms = -1
        self.status, self.clock = '', None

    def maybe_frame(self, fast=False):
        t = self.r.fw.time_ms()
        if t < self.next_ms:
            return
        self.next_ms = t + self.every
        q = self.r.data.qpos
        self.t.append(t)
        self.pose.append(self.r.pose())
        self.qpos.append(np.concatenate([q[a:a + n] for _, a, n in self.joints]))
        d = self.r.data
        self.ctrl.append(d.ctrl.copy())
        self.wheels.append([d.qvel[a] for _, a in self.hinges])
        self.gyro.append(math.degrees(d.cvel[self.r.body][2]))
        self.ir.append([self._ray(n) for n in self.irs])
        if hasattr(self.r, 'signals'):
            sig = {}
            for k, v in self.r.signals().items():      # a pair or list (an IR's lit and dark): one column each
                if isinstance(v, (tuple, list)):
                    sig.update({f'{k}_{i}': x for i, x in enumerate(v)})
                else:
                    sig[k] = v
            if self.fw_names is None:
                self.fw_names = list(sig)
            self.fw.append([float(sig.get(k, np.nan)) for k in self.fw_names])

    def _ray(self, name):
        origin, direction = self.r.sensor_ray(name)
        dist = mujoco.mj_ray(self.r.model, self.r.data, origin, direction, self._group, 1, self.r.body, self._geom)
        return dist * 1000.0 if dist >= 0 else np.nan

    def heard(self, line):      # a view's calls it has nothing to show for
        pass

    def say(self, text):
        pass

    def close(self):
        np.savez_compressed(self.path, t=np.array(self.t, np.int64), pose=np.array(self.pose, np.float32),
                            qpos=np.array(self.qpos, np.float64), names=np.array([j[0] for j in self.joints]),
                            sizes=np.array([j[2] for j in self.joints], np.int64),
                            ctrl=np.array(self.ctrl, np.float64).reshape(len(self.t), len(self.actuators)),
                            ctrl_names=np.array(self.actuators, dtype=str),
                            wheels=np.array(self.wheels, np.float64).reshape(len(self.t), len(self.hinges)),
                            wheel_names=np.array([h[0] for h in self.hinges], dtype=str),
                            gyro_dps=np.array(self.gyro, np.float64),
                            ir_mm=np.array(self.ir, np.float64).reshape(len(self.t), len(self.irs)),
                            ir_names=np.array(self.irs, dtype=str),
                            fw=np.array(self.fw, np.float64).reshape(len(self.fw), len(self.fw_names or [])),
                            fw_names=np.array(self.fw_names or [], dtype=str))
        print(f'trace: {len(self.t)} poses to {self.path}')


SIGNALS = (('ctrl', 'ctrl_names'), ('wheels', 'wheel_names'), ('ir_mm', 'ir_names'), ('fw', 'fw_names'))


class Trace:
    """A --trace file: .t (ms), .pose (x, y mm, heading deg), and each joint's qpos at those times (at())."""

    def __init__(self, path):
        z = np.load(path)
        self.t, self.pose, self.q = z['t'], z['pose'], z['qpos']
        # its signals (traces from before them have none): {group: (names, rows)}
        self.signals = {g: ([str(n) for n in z[names]], z[g]) for g, names in SIGNALS if g in z.files}
        if 'gyro_dps' in z.files:
            self.signals['gyro'] = (['dps'], z['gyro_dps'].reshape(-1, 1))
        self.slices, i = {}, 0
        for name, n in zip(z['names'], z['sizes']):
            self.slices[str(name)] = slice(i, i + int(n))
            i += int(n)

    def index(self, t_ms):
        """The last pose at or before t_ms (the first before the trace starts, the last after it ends)."""
        return int(np.clip(np.searchsorted(self.t, t_ms, side='right') - 1, 0, len(self.t) - 1))

    def at(self, t_ms):
        """{joint: qpos} at t_ms."""
        row = self.q[self.index(t_ms)]
        return {name: row[s] for name, s in self.slices.items()}

    def csv(self, out):
        """All of it as a table: t_ms, x_mm, y_mm, heading_deg, then each signal (group.name)."""
        cols, data = ['t_ms', 'x_mm', 'y_mm', 'heading_deg'], [self.t.reshape(-1, 1), self.pose]
        for group, (names, rows) in self.signals.items():
            if rows.size and len(rows) == len(self.t):
                cols += [f'{group}.{n}' for n in names]
                data.append(rows)
        table = np.hstack([np.asarray(d, np.float64) for d in data])
        out.write(','.join(cols) + '\n')
        for row in table:
            out.write(','.join(f'{v:.6g}' for v in row) + '\n')


def main(argv=None):
    """ratasim trace TRACE.npz [OUT.csv]: a --trace file as CSV (to OUT.csv, or the terminal)."""
    args = sys.argv[1:] if argv is None else argv
    if not args or args[0] in ('-h', '--help'):
        print(main.__doc__)
        return 0
    trace = Trace(args[0])
    if len(args) > 1:
        with open(args[1], 'w') as f:
            trace.csv(f)
        print(f'{args[1]}: {len(trace.t)} rows')
    else:
        trace.csv(sys.stdout)
    return 0


if __name__ == '__main__':
    sys.exit(main())
