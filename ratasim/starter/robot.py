"""The starter robot simulated: its body (model.py) from its numbers (config.py), driven by a firmware on ratasim's
minimal HAL (fw/hal.h, fw/hal_sim.c). Every millisecond: its encoders, distance sensors and gyro into the HAL, 1 ms of
firmware (its tick handler, then main() until it waits), its motors' duty to torques, two physics steps of 0.5 ms."""
import ctypes as C
import math
import os
import random

import mujoco

from ..body import MazeBody
from ..fwlib import FirmwareLib, make
from ..model import MM
from ..motor import DCMotor
from . import config as S
from . import model

FW_DIR = os.path.join(S.HERE, 'fw')
SENSORS = tuple(S.IR_SENSORS)

# Its motors (ratasim/motor.py)
MOTOR = DCMotor(ke=S.MOTOR_KE, r_ohm=S.MOTOR_R_OHM, gear=S.GEAR, efficiency=S.GEAR_EFFICIENCY,
                friction_nm=S.MOTOR_FRICTION_NM)


def build():
    """Its library: its firmware's files (config.FW_DIR: --fw, or the example) with the HAL."""
    return make(FW_DIR, os.path.join(S.BUILD, 'libstarterfw.so'), f'STARTER_FW_DIR={os.path.abspath(S.FW_DIR)}')


class StarterFirmware(FirmwareLib):
    def __init__(self, lib_path, battery_v=S.BATTERY_V):
        super().__init__(lib_path)
        lib = self.lib
        lib.ssim_step.restype = C.c_uint8
        lib.ssim_time_ms.restype = C.c_uint32
        lib.ssim_set_inputs.argtypes = [C.c_int32, C.c_int32, C.c_float]
        lib.ssim_set_wheels.argtypes = [C.c_double, C.c_double]
        lib.ssim_set_ir.argtypes = [C.c_int, C.c_int]
        lib.ssim_set_button.argtypes = [C.c_int]
        lib.ssim_motor.argtypes = [C.c_int]
        lib.ssim_uart_rx.argtypes = lib.ssim_uart_tx.argtypes = [C.c_char_p, C.c_uint32]
        lib.ssim_uart_tx.restype = C.c_uint32
        self._buf = C.create_string_buffer(1 << 16)
        self.state = 0
        if lib.ssim_ir_count() != len(SENSORS):
            raise SystemExit(f'ratasim: hal.h has {lib.ssim_ir_count()} distance sensors (HAL_FL ... HAL_IR_COUNT) and '
                             f'config.py {len(SENSORS)} (IR_SENSORS)')
        lib.ssim_set_battery(round(battery_v * 1000))
        if not lib.ssim_boot():
            raise RuntimeError('ssim_boot failed')

    def step(self, enc, ir, gyro_dps):
        lib = self.lib
        lib.ssim_set_inputs(*enc, gyro_dps)
        for i, mm in enumerate(ir):
            lib.ssim_set_ir(i, mm)
        self.state = lib.ssim_step()
        return lib.ssim_motor(0) / S.DUTY_MAX, lib.ssim_motor(1) / S.DUTY_MAX

    def time_ms(self):
        return self.lib.ssim_time_ms()

    def led(self):
        return bool(self.lib.ssim_led())

    def fan(self):
        return self.lib.ssim_fan() / S.DUTY_MAX

    def send(self, text):
        data = text.encode()
        self.lib.ssim_uart_rx(data, len(data))

    def received(self):
        n = self.lib.ssim_uart_tx(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class StarterRobot(MazeBody):
    IR_SENSORS = S.IR_SENSORS
    IR_AXIS = 1
    IR_FAR_MM, IR_SPREAD_DEG = S.IR_FAR_MM, S.IR_SPREAD_DEG
    START_Z_M = S.WHEEL_RADIUS_MM * MM + 0.0002

    def __init__(self, maze, seed=0, battery_v=S.BATTERY_V):
        self._load(maze, model.scene_xml(maze))
        self.rng = random.Random(seed)
        self.r = S.WHEEL_RADIUS_MM * MM
        self.battery_v = battery_v
        self.button_until = 0
        self.fw = StarterFirmware(build(), battery_v)

    # ---- the operator ----------------------------------------------------------------------------------------
    def press(self, button='button', ms=100):
        """Its one button held for ms."""
        self.button_until = self.fw.time_ms() + ms
        self.fw.lib.ssim_set_button(1)

    def send(self, line):
        """A line typed in a terminal on its serial port."""
        self.fw.send(line + '\n')

    # ---- sensors -----------------------------------------------------------------------------------------------
    def ir_mm(self, name):
        """Its distance along the beam (three rays, their spot), with noise."""
        mm = self.spot_mm(name) + self.rng.gauss(0.0, S.IR_NOISE_MM)
        return int(round(max(0.0, min(mm, S.IR_FAR_MM))))

    def encoders(self):
        q = self.data.qpos
        mm = {s: q[self.wheel_qpos[s]] * self.r / MM for s in 'lr'}
        return tuple(math.floor(mm[s] * 1000.0 / S.MICROMETERS_PER_TICK) for s in 'lr')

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
        self._look(t)
        mujoco.mj_comVel(self.model, self.data)
        enc, ir, gyro = self.encoders(), [self.ir_mm(n) for n in SENSORS], self.gyro_dps()
        self.fw.lib.ssim_set_wheels(*(self.data.qpos[self.wheel_qpos[s]] / (2 * math.pi) for s in 'lr'))
        dl, dr = self.fw.step(enc, ir, gyro)
        self.fed = dict(duty_l=dl, duty_r=dr, fan=self.fw.fan(), enc_l=enc[0], enc_r=enc[1], gyro_dps=gyro,
                        **{f'ir_{n}': v for n, v in zip(SENSORS, ir)})
        self.data.xfrc_applied[self.body, 2] = -S.FAN_DOWNFORCE_N * self.fw.fan() ** 2
        self.data.ctrl[self.act['l']] = MOTOR.torque(dl, self.battery_v, self.data.qvel[self.wheel_dof['l']])
        self.data.ctrl[self.act['r']] = MOTOR.torque(dr, self.battery_v, self.data.qvel[self.wheel_dof['r']])
        for _ in range(2):
            self._step()
        return self.fw.state
