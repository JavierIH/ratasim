"""Ocelli simulated: MuJoCo physics, its motors, encoders, gyro, IR sensors and battery around its firmware on its
simulated chip (ocelli/fw, through ctypes). Every half millisecond: its encoders' magnets, its gyro, its sensors'
light, half a millisecond of firmware, its motors' duties to torques, one physics step.

Its motors (config.py): a FAULHABER 0816 K 003 SR each side, torque = k (V - k w) / R at its shaft, V its duty times
its battery's voltage (its DRV8835 in PHASE/ENABLE: its outputs low between pulses, and stopped: braking), through
its 13:38 gears to both wheels of its side (model.py: they turn as one); its motor's friction and its rotor's inertia
at its front wheel's joint.
Its IR sensors: each emitter's spot to the walls (ratasim/ir.py, its rays' light A / d^2 and their incidence's
cosine), A from its side sensors' references (global.c: what each reads with the robot centred).
Its encoders: AS5055A, a magnet on each front wheel's shaft: 4096 a turn, the left one counting up going forward,
the right one down (its firmware's signs).
"""
import ctypes as C
import math
import os
import random

import mujoco

from ..body import MazeBody
from ..motor import DCMotor
from ..fwlib import FirmwareLib, make
from ..hand import Hand
from ..ir import Beam, Hits, sigma_from_half_angle
from ..model import WALL_GROUP
from .. import config as RC
from . import config as O
from . import model

FW_DIR = os.path.join(O.HERE, 'fw')
# Its motors as ratasim/motor.py models them (its _drive's equation, its driver's resistance in), for ratasim bench
MOTOR = DCMotor(ke=O.MOTOR_K, r_ohm=O.MOTOR_R_OHM + O.DRIVER_R_OHM, gear=O.GEAR, efficiency=O.GEAR_EFFICIENCY)
LIB = os.path.join(O.BUILD, 'libocellifw.so')
STEP_NS = 500000
IR_BEAM = Beam(sigma_from_half_angle(O.IR_HALF_DEG))
COUNTS_PER_V = 4096 / 3.3
BUTTONS = {'sw0': 0, 'sw1': 1, 'sw2': 2, 0: 0, 1: 1, 2: 2}


def build():
    return make(FW_DIR, LIB, f'OCELLI_DIR={O.OCELLI_DIR}')


def side_gains(sensors):
    """Each sensor's A (V mm^2: what it reads is A / d^2 times its incidence's cosine; config.py): its sides' from
    their references with the robot centred in a cell (its axis to the side wall, its incidence), its fronts' from
    their thresholds at the far wall of the cell it enters, times its sides' mean margin."""
    half = RC.CELL_MM / 2 - RC.WALL_MM / 2
    out = {}
    for name in ('L', 'R'):
        _, (x, y), deg = sensors[name]
        c = abs(math.cos(math.radians(deg)))
        d = (half - abs(x)) / c                     # along its axis to the wall
        out[name] = O.SIDE_REF_V[name] * d * d / c
    margin = sum(O.SIDE_REF_V[n] / O.TH_V[n] for n in ('L', 'R')) / 2
    for name in ('FL', 'FR'):
        _, (x, y), deg = sensors[name]
        c = abs(math.sin(math.radians(deg)))
        d = (RC.CELL_MM - RC.WALL_MM / 2 - y) / c   # the robot at the cell's edge: along its axis to its far wall
        out[name] = O.TH_V[name] * margin * d * d / c
    return out


class OFirmware(FirmwareLib):
    """One boot of its firmware: its own copy of the library (its globals start as on the chip)."""

    def __init__(self, lib_path, seed=0):
        super().__init__(lib_path)
        lib = self.lib
        lib.osim_boot.argtypes = [C.c_uint64]
        lib.osim_run_until.argtypes = [C.c_uint64]
        lib.osim_run_until.restype = C.c_uint8
        lib.osim_time_ns.restype = C.c_uint64
        lib.osim_set_encoder.argtypes = [C.c_int, C.c_double, C.c_double]
        lib.osim_set_ir.argtypes = [C.c_int, C.c_double]
        lib.osim_set_noise.argtypes = [C.c_double, C.c_double]
        lib.osim_set_gyro.argtypes = [C.c_double]
        lib.osim_set_battery.argtypes = [C.c_double]
        lib.osim_set_switch.argtypes = [C.c_int, C.c_int]
        lib.osim_motor.argtypes = [C.c_int, C.POINTER(C.c_double)]
        lib.osim_leds.restype = C.c_uint32
        lib.osim_console.argtypes = [C.c_char_p, C.c_uint32]
        lib.osim_console.restype = C.c_uint32
        self._buf = C.create_string_buffer(1 << 16)
        self._duty = C.c_double()
        self.state = 0
        lib.osim_set_noise(O.IR_NOISE, O.GYRO_NOISE_DPS)
        if not lib.osim_boot(seed):
            raise RuntimeError('osim_boot failed')

    def run_until(self, t_ns):
        self.state = self.lib.osim_run_until(int(t_ns))
        return self.state

    def time_ns(self):
        return self.lib.osim_time_ns()

    def time_ms(self):
        return self.lib.osim_time_ns() // 1000000

    def motor(self, side):
        """(driven, duty): its driver drives it (duty of its battery, + forward), or brakes it."""
        driven = self.lib.osim_motor(side, C.byref(self._duty))
        return bool(driven), self._duty.value

    def var(self, name, ctype=C.c_float):
        return ctype.in_dll(self.lib, name).value

    def position(self):
        """Its own idea of where it is (global.c: mypos): (x, y, dir 0 north .. 3 west)."""
        class Pos(C.Structure):
            _fields_ = [('x', C.c_short), ('y', C.c_short), ('dir', C.c_int)]
        p = Pos.in_dll(self.lib, 'mypos')
        return p.x, p.y, p.dir

    def received(self):
        n = self.lib.osim_console(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class ORobot(MazeBody):
    IR_AXIS = 2
    START_Z_M = 0.0002                  # its frame's origin on the floor, between its wheels
    LIFT_M = 0.08

    def __init__(self, maze, seed=0, battery_v=O.BATTERY_V):
        self.IR_SENSORS = O.ir_sensors()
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
        self.wheel_qpos = {w: m.joint(f'wheel_{w}').qposadr[0] for w in model.WHEELS}
        self.wheel_dof = {w: m.joint(f'wheel_{w}').dofadr[0] for w in model.WHEELS}
        self.act = {s: m.actuator(f'motor_{s}').id for s in 'lr'}
        self.sites = {n: m.site(f'ir_{n}').id for n in self.IR_SENSORS}
        self.hits = Hits(m, self.data, WALL_GROUP, self.body, 2000.0)
        self.gain = side_gains(self.IR_SENSORS)
        self.battery_v = battery_v
        self.gyro_bias = O.GYRO_BIAS_DPS * (1 if self.rng.random() < 0.5 else -1)
        self.hand = Hand(self.model, self.data)
        self.lifted = None
        self.buttons = {}               # switch: pressed until (ms)
        self.fw = OFirmware(build(), seed)
        self.fw.lib.osim_set_battery(battery_v)
        self.enc_zero = {s: self.data.qpos[self.wheel_qpos[s]] for s in 'lr'}

    # ---- the operator ------------------------------------------------------------------------------------------
    def press(self, button='sw1', ms=150):
        """One of its switches: SW0 (its mode up), SW1 (go), SW2 (its mode down)."""
        if button not in BUTTONS:
            raise ValueError(f'no switch {button!r} (sw0, sw1, sw2)')
        self.buttons[BUTTONS[button]] = self.fw.time_ms() + ms

    def cover(self, sensors, ms=None):
        raise ValueError('Ocelli is started with its switches')

    # ---- sensors -----------------------------------------------------------------------------------------------
    def ir_counts(self):
        """Each sensor's reading (lit minus dark, counts): its spot's light (ratasim/ir.py, IR_BEAM), each ray's
        A / d^2 at the length it reaches a wall or post, and the cosine of its incidence."""
        R = self.data.site_xmat
        out = {}
        for name, (_, _, deg) in self.IR_SENSORS.items():
            sid = self.sites[name]
            a = self.gain[name]
            volts = IR_BEAM.light(self.hits, self.data.site_xpos[sid], R[sid].reshape(3, 3), deg,
                                  lambda mm, a=a: a / max(mm, 5.0) ** 2)
            out[name] = min(volts * COUNTS_PER_V, 4095.0 - O.IR_DARK)
        return out

    def _gyro(self):
        return math.degrees(self.data.qvel[self.free_dof + 5]) + self.gyro_bias

    def signals(self):
        """What its firmware was given (its last half millisecond) and gives back now (--trace: ratasim/trace.py)."""
        out = dict(getattr(self, 'fed', {}))
        for i, s in enumerate('lr'):
            driven, duty = self.fw.motor(i)
            out[f'duty_{s}'] = duty if driven else 0.0
        return out

    # ---- its motors --------------------------------------------------------------------------------------------
    def _drive(self):
        k, r = O.MOTOR_K, O.MOTOR_R_OHM + O.DRIVER_R_OHM
        for i, s in enumerate('lr'):
            driven, duty = self.fw.motor(i)
            w = O.GEAR * self.data.qvel[self.wheel_dof[s]]     # its motor's shaft (rad/s)
            v = duty * self.battery_v if driven else 0.0              # stopped: braking
            self.data.ctrl[self.act[s]] = O.GEAR * O.GEAR_EFFICIENCY * k * (v - k * w) / r

    # ---- half a millisecond --------------------------------------------------------------------------------------
    def _inputs(self):
        t = self.fw.time_ms()
        lib = self.fw.lib
        for b in range(3):
            lib.osim_set_switch(b, 1 if t < self.buttons.get(b, -1) else 0)
        mujoco.mj_kinematics(self.model, self.data)
        for i, s in enumerate('lr'):
            q = self.data.qpos[self.wheel_qpos[s]] - self.enc_zero[s]
            w = self.data.qvel[self.wheel_dof[s]]
            sign = 1 if s == 'l' else -1
            lib.osim_set_encoder(i, sign * q, sign * w * 1e-9)
        ir = self.ir_counts()
        for name, counts in ir.items():
            lib.osim_set_ir(self.IR_SENSORS[name][0], counts)
        gyro = self._gyro()
        lib.osim_set_gyro(gyro)
        self.fed = dict(gyro_dps=gyro, **{f'ir_{n}': v for n, v in ir.items()})

    def step(self):
        """One millisecond: two half-millisecond steps."""
        for _ in range(2):
            self._inputs()
            t = self.fw.time_ns()
            if self.fw.run_until(t - t % STEP_NS + STEP_NS):
                return self.fw.state
            self._drive()
            if self.lifted is not None:
                self.data.qpos[self.free_qpos:self.free_qpos + 7] = self.lifted
                self.data.qvel[self.free_dof:self.free_dof + 6] = 0
            mujoco.mj_step(self.model, self.data)
        return self.fw.state

    def leds(self):
        """Its four LEDs (PC6..9: bits 0-3)."""
        return self.fw.lib.osim_leds()

    def led(self):
        """The colour its LEDs show, for videos: any of its four lit."""
        return (0.3, 0.5, 1.0) if self.leds() else (0.0, 0.0, 0.0)

    def map_walls(self):
        """Its map (global.c: wall[16][16], 2 bits a side: 0 none, 1 a wall, 2 unknown) against the maze: (walls
        and openings it has seen, [those it got wrong: (x, y, side, it saw a wall)])."""
        from ..maze import E, N, S, W
        n = self.maze.size
        raw = (C.c_uint8 * (16 * 16)).in_dll(self.fw.lib, 'wall')
        seen, wrong = 0, []
        for x in range(n):
            for y in range(n):
                b = raw[x * 16 + y]
                for side, shift, d in (('N', 0, N), ('E', 2, E), ('S', 4, S), ('W', 6, W)):
                    v = (b >> shift) & 3
                    if v in (0, 1):
                        seen += 1
                        if bool(v) != self.maze.has(x, y, d):
                            wrong.append((x, y, side, bool(v)))
        return seen, wrong
