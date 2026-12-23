"""NezumiBot simulated: MuJoCo physics, its N20 motors, encoders and Sharp sensors around its firmware (nezumibot/fw,
through ctypes). Every millisecond: inputs to the firmware, 1 ms of firmware (its SysTick, then its main loop until
it waits), its PWM to motor torques, two physics steps of 0.5 ms.

Its sensors are Ratatron's (the same Sharp GP2Y0A51SK0F where Ratatron has them): Ratatron's rays, hold and noise, and
each one's counts for a distance from Ratatron's own measured calibration, inverted, its reference offsets included
(config.py has them: Ratatron's repository is not needed).
"""
import ctypes as C
import math
import os
import random

import numpy as np

from ..model import MM
from ..fwlib import FirmwareLib, make
from ..motor import DCMotor
from ..body import MazeBody
from . import config as N
from . import model
from .config import IR_FAR_MM, IR_NOISE_MM, IR_PERIOD_MS

FW_DIR = os.path.join(N.HERE, 'fw')

# Its motors (ratasim/motor.py)
MOTOR = DCMotor(ke=N.MOTOR_KE, r_ohm=N.MOTOR_R_OHM, gear=N.GEAR, efficiency=N.GEAR_EFFICIENCY,
                friction_nm=N.MOTOR_FRICTION_NM)


def build():
    return make(FW_DIR, os.path.join(N.BUILD, 'libnezumifw.so'), f'NEZUMIBOT_DIR={N.NEZUMI_DIR}')


def raw_offsets():
    """Its makers' per-sensor offsets (sensors.c, get_sensor_raw: what they add to a sensor's counts), set on the
    robot so that its sensors read alike: the sensors they are added to read that much less than the others."""
    import re
    names = {'SENSOR_FRONT_LEFT': 'FL', 'SENSOR_LEFT': 'SL', 'SENSOR_RIGHT': 'SR', 'SENSOR_FRONT_RIGHT': 'FR'}
    text = open(os.path.join(N.NEZUMI_DIR, 'source_code', 'src', 'sensors.c')).read()
    body = text.split('uint16_t get_sensor_raw(enum SENSORS index)')[1].split('\n}')[0]
    found = re.findall(r'if\s*\(\s*index\s*==\s*(SENSOR_\w+)\s*\)\s*\{\s*return\s+sensors_raw\[index\]\s*\+\s*(\d+)', body)
    return {names[k]: int(v) for k, v in found}


def sharp_tables():
    """Each sensor's reading (mm) for every count 0..4095, in single precision as Ratatron's firmware works it out, and
    its offset from the beam."""
    x = np.arange(4096, dtype=np.float32)
    tables, offset = {}, {}
    for name, cubic in N.SHARP_CUBIC.items():
        a, b, c, d = np.float32(cubic)
        tables[name] = np.clip(((a * x + b) * x + c) * x + d, 0, N.SHARP_MAX_MM).astype(np.float64)
    half = 0.5 * N.LANE_MM
    for name, ((x, y, _), deg) in N.IR_SENSORS.items():
        beam = half - y if name in ('FL', 'FR') else (half - abs(x)) / abs(math.cos(math.radians(deg)))
        offset[name] = N.SHARP_CENTRED_MM[name] - beam
    return tables, offset


class NFirmware(FirmwareLib):
    def __init__(self, lib_path):
        super().__init__(lib_path)
        lib = self.lib
        lib.nsim_step.restype = C.c_uint8
        lib.nsim_time_ms.restype = C.c_uint32
        lib.nsim_set_encoders.argtypes = [C.c_int32, C.c_int32]
        lib.nsim_set_sensors.argtypes = [C.c_uint16] * 4
        lib.nsim_get_motors.argtypes = [C.POINTER(C.c_int16), C.POINTER(C.c_int16), C.POINTER(C.c_uint8)]
        lib.nsim_uart_tx.argtypes = [C.c_char_p, C.c_uint32]
        lib.nsim_uart_tx.restype = C.c_uint32
        lib.nsim_set_start_module.argtypes = [C.c_uint8]
        self._l, self._r, self._en = C.c_int16(), C.c_int16(), C.c_uint8()
        self._buf = C.create_string_buffer(1 << 16)
        self.state = 0
        if not lib.nsim_boot():
            raise RuntimeError('nsim_boot failed')

    def step(self, enc, counts):
        lib = self.lib
        lib.nsim_set_encoders(*enc)
        lib.nsim_set_sensors(*counts)
        self.state = lib.nsim_step()
        lib.nsim_get_motors(C.byref(self._l), C.byref(self._r), C.byref(self._en))
        return self._l.value / N.PWM_MAX, self._r.value / N.PWM_MAX, bool(self._en.value)

    def time_ms(self):
        return self.lib.nsim_time_ms()

    def global_bool(self, name):
        return bool(C.c_bool.in_dll(self.lib, name).value)

    def received(self):
        n = self.lib.nsim_uart_tx(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class NRobot(MazeBody):
    IR_SENSORS = N.IR_SENSORS
    IR_AXIS = 1
    IR_FAR_MM, IR_SPREAD_DEG = N.IR_FAR_MM, N.IR_SPREAD_DEG
    START_Z_M = -N.GROUND_Z_MM * MM + 0.0002
    LIFT_M = 0.08      # held over the maze: its sensors see over the walls

    def __init__(self, maze, seed=0, battery_v=N.BATTERY_V):
        self._load(maze, model.scene_xml(maze))
        self.rng = random.Random(seed)
        self.r = N.WHEEL_RADIUS_MM * MM
        self.battery_v = battery_v
        self.tables, self.offset = sharp_tables()
        self.raw_offset = raw_offsets()
        self.held = {n: IR_FAR_MM for n in N.SENSORS}
        self.phase = {n: self.rng.randrange(IR_PERIOD_MS) for n in N.SENSORS}
        self.fw = NFirmware(build())

    # ---- the operator ----------------------------------------------------------------------------------------
    def press(self, button, ms=100):
        raise ValueError('NezumiBot has no buttons: it is started with a hand')

    def start_module(self, started):
        """Its start/stop module (a minisumo start module on PB9, since 2024: main.c, controlHand.c) told by its
        remote to start (its line high) or to stop (low: its wall follower sets its motors to 0)."""
        self.fw.lib.nsim_set_start_module(1 if started else 0)

    # ---- sensors -----------------------------------------------------------------------------------------------
    def _counts(self, name, reading):
        table = self.tables[name]       # decreasing
        i = int(np.searchsorted(-table, -reading))
        if i <= 0:
            return 0
        if i >= 4096:
            return 4095
        a, b = table[i - 1], table[i]
        return int(round(i - 1 + (a - reading) / (a - b))) if a != b else i

    def sensors(self, t):
        """ADC counts in the DMA's order; each sensor measures every 16 ms and holds its output, less what its
        makers add back to it (raw_offsets)."""
        out = []
        for name in N.SENSORS:
            if (t + self.phase[name]) % IR_PERIOD_MS == 0:
                beam = self.spot_mm(name)
                self.held[name] = min(beam + self.offset[name], IR_FAR_MM) + self.rng.gauss(0.0, IR_NOISE_MM)
            out.append(max(0, self._counts(name, self.held[name]) - self.raw_offset.get(name, 0)))
        return out

    def encoders(self):
        q = self.data.qpos
        mm = {s: q[self.wheel_qpos[s]] * self.r / MM for s in 'lr'}
        return tuple(math.floor(mm[s] * 1000.0 / N.MICROMETERS_PER_TICK) for s in 'lr')

    def signals(self):
        """What its firmware was given and gave back, its last millisecond (--trace: ratasim/trace.py)."""
        return getattr(self, 'fed', {})

    # ---- one millisecond -------------------------------------------------------------------------------------
    def _torque(self, s, duty, enabled):
        w = self.data.qvel[self.wheel_dof[s]]
        return MOTOR.torque(duty, self.battery_v, w) if enabled else MOTOR.coast(w)

    def step(self):
        t = self.fw.time_ms()
        self._look(t)
        enc, counts = self.encoders(), self.sensors(t)
        dl, dr, en = self.fw.step(enc, counts)
        self.fed = dict(duty_l=dl, duty_r=dr, enabled=en, enc_l=enc[0], enc_r=enc[1],
                        **{f'adc_{n}': v for n, v in zip(N.SENSORS, counts)})
        self.data.ctrl[self.act['l']] = self._torque('l', dl, en)
        self.data.ctrl[self.act['r']] = self._torque('r', dr, en)
        for _ in range(2):
            self._step()
        return self.fw.state
