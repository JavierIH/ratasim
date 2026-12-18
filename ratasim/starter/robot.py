"""The starter robot simulated: NezumiBot's body (its MuJoCo model, N20 motors and encoders: ratasim/nezumibot) driven
by a firmware on ratasim's minimal HAL (fw/hal.h, fw/hal_sim.c). Every millisecond: its encoders, distance sensors
and gyro into the HAL, 1 ms of firmware (its tick handler, then main() until it waits), its motors' duty to torques,
two physics steps of 0.5 ms."""
import ctypes as C
import math
import os
import random

import mujoco
import numpy as np

from ..body import MazeBody
from ..fwlib import FirmwareLib, make
from ..hand import Hand
from ..model import MM, WALL_GROUP
from ..nezumibot import model
from ..nezumibot.robot import MOTOR     # its motors: NezumiBot's N20 (ratasim/motor.py)
from . import config as S
from .config import N

FW_DIR = os.path.join(S.HERE, 'fw')


def build(fw=None):
    """Its library: the .c files in fw (by default the example) with the HAL."""
    fw = os.path.abspath(os.path.expanduser(fw or S.EXAMPLE))
    if not os.path.isdir(fw):
        raise SystemExit(f'ratasim starter: --fw {fw}: not a folder')
    return make(FW_DIR, os.path.join(S.BUILD, 'libstarterfw.so'), f'STARTER_FW_DIR={fw}')


class StarterFirmware(FirmwareLib):
    def __init__(self, lib_path):
        super().__init__(lib_path)
        lib = self.lib
        lib.ssim_step.restype = C.c_uint8
        lib.ssim_time_ms.restype = C.c_uint32
        lib.ssim_set_inputs.argtypes = [C.c_int32, C.c_int32] + [C.c_int] * 4 + [C.c_float]
        lib.ssim_set_button.argtypes = [C.c_int]
        lib.ssim_motor.argtypes = [C.c_int]
        lib.ssim_uart_tx.argtypes = [C.c_char_p, C.c_uint32]
        lib.ssim_uart_tx.restype = C.c_uint32
        self._buf = C.create_string_buffer(1 << 16)
        self.state = 0
        if not lib.ssim_boot():
            raise RuntimeError('ssim_boot failed')

    def step(self, enc, ir, gyro_dps):
        lib = self.lib
        lib.ssim_set_inputs(*enc, *ir, gyro_dps)
        self.state = lib.ssim_step()
        return lib.ssim_motor(0) / S.DUTY_MAX, lib.ssim_motor(1) / S.DUTY_MAX

    def time_ms(self):
        return self.lib.ssim_time_ms()

    def led(self):
        return bool(self.lib.ssim_led())

    def received(self):
        n = self.lib.ssim_uart_tx(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class StarterRobot(MazeBody):
    IR_SENSORS = N.IR_SENSORS
    IR_AXIS = 1
    START_Z_M = -N.GROUND_Z_MM * MM + 0.0002

    def __init__(self, maze, seed=0, fw=None, battery_v=N.BATTERY_V):
        self.maze = maze
        self.model = mujoco.MjModel.from_xml_string(model.scene_xml(maze))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.rng = random.Random(seed)
        m = self.model
        self.body = m.body('robot').id
        self.free_qpos = m.joint('robot').qposadr[0]
        self.free_dof = m.joint('robot').dofadr[0]
        self.hulls = {m.geom('hull').id}
        self.wheel_qpos = {s: m.joint(f'wheel_{s}').qposadr[0] for s in 'lr'}
        self.wheel_dof = {s: m.joint(f'wheel_{s}').dofadr[0] for s in 'lr'}
        self.act = {s: m.actuator(f'motor_{s}').id for s in 'lr'}
        self.sites = {n: m.site(f'ir_{n}').id for n in S.SENSORS}
        self.ray_group = np.zeros(6, np.uint8)
        self.ray_group[WALL_GROUP] = 1
        self.ray_geom = np.zeros(1, np.int32)
        self.r = N.WHEEL_RADIUS_MM * MM
        self.battery_v = battery_v
        self.hand = Hand(self.model, self.data)
        self.lifted = None
        self.button_until = 0
        self.fw = StarterFirmware(build(fw))
        self.enc_zero = {s: self.data.qpos[self.wheel_qpos[s]] for s in 'lr'}

    # ---- the operator ----------------------------------------------------------------------------------------
    def press(self, button='button', ms=100):
        """Its one button held for ms."""
        self.button_until = self.fw.time_ms() + ms
        self.fw.lib.ssim_set_button(1)

    # ---- sensors -----------------------------------------------------------------------------------------------
    def _ray(self, origin, direction):
        d = mujoco.mj_ray(self.model, self.data, origin, direction, self.ray_group, 1, self.body, self.ray_geom)
        return d / MM if d >= 0 else S.IR_FAR_MM

    def ir_mm(self, name):
        """Its distance along the beam (three rays, their spot), with noise."""
        origin, direction = self.sensor_ray(name)
        inv = 0.0
        for spread in (-S.IR_SPREAD_DEG, 0.0, S.IR_SPREAD_DEG):
            a = math.radians(spread)
            c, s = math.cos(a), math.sin(a)
            d = np.array([c * direction[0] - s * direction[1], s * direction[0] + c * direction[1], direction[2]])
            inv += 1.0 / max(min(self._ray(origin, d), S.IR_FAR_MM), 1.0)
        mm = 3.0 / inv + self.rng.gauss(0.0, S.IR_NOISE_MM)
        return int(round(max(0.0, min(mm, S.IR_FAR_MM))))

    def encoders(self):
        q = self.data.qpos
        mm = {s: (q[self.wheel_qpos[s]] - self.enc_zero[s]) * self.r / MM for s in 'lr'}
        return tuple(math.floor(mm[s] * 1000.0 / N.MICROMETERS_PER_TICK) for s in 'lr')

    def gyro_dps(self):
        w = self.data.cvel[self.body][2]    # its angular velocity about the world's z (its chassis is level)
        return math.degrees(w) + self.rng.gauss(0.0, S.GYRO_NOISE_DPS)

    def signals(self):
        """What its firmware was given and gave back, its last millisecond (--trace: ratasim/trace.py)."""
        return getattr(self, 'fed', {})

    # ---- one millisecond -------------------------------------------------------------------------------------
    def step(self):
        t = self.fw.time_ms()
        if self.button_until and t >= self.button_until:
            self.button_until = 0
            self.fw.lib.ssim_set_button(0)
        if self.hand.sensors and t < self.hand.until:
            self.hand.cover([self.sensor_ray(n) for n in self.hand.sensors])
        elif self.hand.sensors:
            self.hand.sensors = ()
            self.hand.away()
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comVel(self.model, self.data)
        enc, ir, gyro = self.encoders(), [self.ir_mm(n) for n in S.SENSORS], self.gyro_dps()
        dl, dr = self.fw.step(enc, ir, gyro)
        self.fed = dict(duty_l=dl, duty_r=dr, enc_l=enc[0], enc_r=enc[1], gyro_dps=gyro,
                        **{f'ir_{n}': v for n, v in zip(S.SENSORS, ir)})
        self.data.ctrl[self.act['l']] = MOTOR.torque(dl, self.battery_v, self.data.qvel[self.wheel_dof['l']])
        self.data.ctrl[self.act['r']] = MOTOR.torque(dr, self.battery_v, self.data.qvel[self.wheel_dof['r']])
        for _ in range(2):
            if self.lifted is not None:
                self.data.qpos[self.free_qpos:self.free_qpos + 7] = self.lifted
                self.data.qvel[self.free_dof:self.free_dof + 6] = 0
            mujoco.mj_step(self.model, self.data)
        return self.fw.state
