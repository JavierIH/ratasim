"""The MMkit simulated: MuJoCo physics, its steppers, its IR sensors, its button and selector around the PORTed
firmware on its simulated ATmega32U4 (mmkit/fw, through ctypes). Every half millisecond: its sensors' light, half a
millisecond of firmware, its motors' steps to torques, one physics step.

Its steppers (config.py): each wheel on a 1.8 deg stepper, no gears. Its rotor is pulled towards the angle of the
steps its firmware has given it (mchip.cpp counts its STEP pulses, their direction and its microstep mode): a
torque T sin(50 e) for e its wheel behind that angle (its rotor's 50 pole pairs), and a damping against its field's
speed; past half a full step behind, the pull turns over: it loses steps, as a real stepper does. Disabled (its
nENABLE high), no torque. It has no encoders: its firmware counts the steps it gave.
Its IR sensors: each emitter's spot to the walls (ratasim/ir.py), light A / d^2 and its incidence's cosine, A from its
makers' calibrations (parameters.h).
"""
import ctypes as C
import math
import os
import random


from ..body import MazeBody
from ..fwlib import FirmwareLib, make
from ..ir import Beam, sigma_from_half_angle
from .. import config as RC
from . import config as M
from . import model

FW_DIR = os.path.join(M.HERE, 'fw')
STEP_NS = 500000
IR_BEAM = Beam(sigma_from_half_angle(M.IR_HALF_DEG))
HAND_OUT_MM = 20.0          # the hand's middle that far out of its sensor: it covers that one, not the other front one
FIELD_TAU_S = 0.015         # its field's speed: its steps' rate over about 15 ms
UNIT_RAD = 2 * math.pi / M.FULL_STEPS_PER_REV / M.MICROSTEP_UNITS      # a 1/32 step


def build(goal=0x77):
    """Its firmware with its goal (maze.h's GOAL: a cell, x * 16 + y; fw/Makefile)."""
    return make(FW_DIR, os.path.join(M.BUILD, f'libmmkitfw-0x{goal:02x}.so'), f'PORTED_DIR={M.PORTED_DIR}',
                f'GOAL=0x{goal:02x}')


def front_tables():
    """Its makers' measured front sensors (sensors.cpp: frontSumTable, frontDiffTable): the sum and the difference
    (left less right) of their normalised readings (100 at their calibration) at each step of distance, from close
    (0) to far (126)."""
    import re
    text = open(os.path.join(M.PORTED_DIR, 'src', 'sensors.cpp')).read()
    get = lambda name: [int(v) for v in re.search(name + r'\[\] = \{([^}]*)\}', text)[1].split(',') if v.strip()]
    return get('frontSumTable'), get('frontDiffTable')


def front_index(mm):
    """Its tables' step for a front sensor mm from the wall ahead (along its axis): their calibration (its tail against
    the back wall: sum 200, step 68.5) and where its firmware stops facing a wall (adjustFrontDistance: step 10), the
    robot centred. Along its axis these are TAIL_BACK_MM / sin(its axis) apart: 54.8 mm for its 58.5 steps, a step
    about a millimetre (its makers' calibration sheet, doc/front-sensor-calibration.xlsx: its "distance", 1 to
    127)."""
    return 10 + (mm - FRONT_CENTRED_MM) / FRONT_MM_PER_STEP


_FRONT_SIN = abs(math.sin(math.radians(M.IR_SENSORS['LF'][3])))
FRONT_CENTRED_MM = (RC.CELL_MM / 2 - RC.WALL_MM / 2 - M.IR_SENSORS['LF'][2][1]) / _FRONT_SIN
FRONT_MM_PER_STEP = M.TAIL_BACK_MM / _FRONT_SIN / (68.5 - 10)


def gains():
    """Each sensor's A (counts mm^2): its makers' calibrations at their distances (config.CAL)."""
    half = RC.CELL_MM / 2 - RC.WALL_MM / 2
    out = {}
    for name, (_, _, (x, y), deg) in M.IR_SENSORS.items():
        a = math.radians(deg)
        if name in ('LF', 'RF'):            # its tail against the back wall: its axle TAIL_BACK_MM behind the centre
            c = abs(math.sin(a))
            d = (half + M.TAIL_BACK_MM - y) / c
        else:                               # centred: to the side wall
            c = abs(math.cos(a))
            d = (half - abs(x)) / c
        out[name] = M.CAL[name] * d * d / c
    return out


class MFirmware(FirmwareLib):
    """One boot of its firmware: its own copy of the library (its globals start as on the chip)."""

    def __init__(self, lib_path):
        super().__init__(lib_path)
        lib = self.lib
        lib.msim_run_until.argtypes = [C.c_uint64]
        lib.msim_run_until.restype = C.c_uint8
        lib.msim_time_ns.restype = C.c_uint64
        lib.msim_steps.restype = C.c_int64
        lib.msim_serial_tx.argtypes = [C.c_char_p, C.c_uint32]
        lib.msim_serial_tx.restype = C.c_uint32
        lib.msim_serial_rx.argtypes = [C.c_char_p, C.c_uint32]
        self._buf = C.create_string_buffer(1 << 16)
        self.state = 0
        if not lib.msim_boot():
            raise RuntimeError('msim_boot failed')

    def run_until(self, t_ns):
        self.state = self.lib.msim_run_until(int(t_ns))
        return self.state

    def time_ns(self):
        return self.lib.msim_time_ns()

    def time_ms(self):
        return self.lib.msim_time_ns() // 1000000

    def send(self, text):
        data = text.encode()
        self.lib.msim_serial_rx(data, len(data))

    def received(self):
        n = self.lib.msim_serial_tx(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class MRobot(MazeBody):
    IR_SENSORS = M.IR_SENSORS
    IR_AXIS = 3
    START_BACK_MM = M.START_BACK_MM
    START_Z_M = 0.0002
    IR_FAR_MM = 2000.0
    HAND_MM = 25.0

    def __init__(self, maze, seed=0, goal=0x77, run=True):
        self._load(maze, model.scene_xml(maze))
        self.rng = random.Random(seed)
        self.gain = gains()
        self.front = front_tables()
        self.button_until = -1
        self.fw = MFirmware(build(goal))
        self.fw.lib.msim_set_input(M.SEL1, 1 if run else 0)
        self.cmd_prev = {s: 0.0 for s in 'lr'}           # its commanded angle a half millisecond ago
        self.cmd_rate = {s: 0.0 for s in 'lr'}

    # ---- the operator ------------------------------------------------------------------------------------------
    def press(self, button='button', ms=200):
        """Its button (in parallel with its selector's SW2)."""
        if button != 'button':
            raise ValueError(f'no button {button!r}: its one is "button"')
        self.button_until = self.fw.time_ms() + ms

    def set_switches(self, value):
        """Its selector's SEL1: 1 its whole run of the maze (search, then its two runs), 0 its search only."""
        self.fw.lib.msim_set_input(M.SEL1, 1 if value else 0)

    def send(self, line):
        """A line typed on its serial port (its CLI reads characters: w, m, M, r, s, p, x ...)."""
        self.fw.send(line + '\n')

    # ---- sensors -----------------------------------------------------------------------------------------------
    def _front_counts(self, name, mm):
        """A front sensor's counts mm from a wall: its makers' tables (front_tables) at its step, its half of their
        sum and difference, as its calibration's counts; past their far end, falling as the distance squared."""
        i = front_index(mm)
        sums, diffs = self.front
        sign = 1 if name == 'LF' else -1
        if i >= len(sums) - 1:
            k = len(sums) - 1
            far = mm - (i - k) * FRONT_MM_PER_STEP                     # the mm of its tables' far end
            n = (sums[k] + sign * diffs[k]) / 2 * (far / mm) ** 2
        else:
            j = max(i, 0.0)
            a, f = int(j), j - int(j)
            s = sums[a] + f * (sums[a + 1] - sums[a])
            d = diffs[a] + f * (diffs[a + 1] - diffs[a])
            n = (s + sign * d) / 2
        return n * M.CAL[name] / 100

    def ir_counts(self):
        out = {}
        for name, (_, _, _, deg) in M.IR_SENSORS.items():
            if name in ('LF', 'RF'):
                f = lambda mm, n=name: self._front_counts(n, mm)
            else:
                f = lambda mm, a=self.gain[name]: a / max(mm, 5.0) ** 2
            light = IR_BEAM.light(self.hits, self.sites[name], deg, f)
            out[name] = min(max(light, 0.0), 1023.0 - M.IR_DARK)
        return out

    # ---- its steppers ------------------------------------------------------------------------------------------
    def _drive(self):
        lib = self.fw.lib
        enabled = lib.msim_enabled()
        k = STEP_NS * 1e-9 / FIELD_TAU_S
        for i, s in enumerate('lr'):
            cmd = lib.msim_steps(i) * UNIT_RAD
            # its field's speed: the steps' rate, smoothed (its steps come one by one)
            self.cmd_rate[s] += k * ((cmd - self.cmd_prev[s]) / (STEP_NS * 1e-9) - self.cmd_rate[s])
            self.cmd_prev[s] = cmd
            if not enabled:
                self.data.ctrl[self.act[s]] = 0.0
                continue
            q = self.data.qpos[self.wheel_qpos[s]]
            w = self.data.qvel[self.wheel_dof[s]]
            self.data.ctrl[self.act[s]] = (M.MOTOR_TORQUE_NM * math.sin(50 * (cmd - q))
                                           - M.MOTOR_DAMPING * (w - self.cmd_rate[s]))

    def lost_steps(self):
        """Each motor's wheel behind (+) or ahead of its steps, in full steps."""
        out = {}
        for i, s in enumerate('lr'):
            cmd = self.fw.lib.msim_steps(i) * UNIT_RAD
            q = self.data.qpos[self.wheel_qpos[s]]
            out[s] = (cmd - q) / (2 * math.pi / M.FULL_STEPS_PER_REV)
        return out

    def hand_rays(self):
        """Its makers' finger: in front of that sensor only."""
        side = 1 if M.IR_SENSORS[self.hand.sensors[0]][2][0] > 0 else -1
        right = self.data.xmat[self.body].reshape(3, 3)[:, 0]
        return [(o + right * side * HAND_OUT_MM / 1000, d) for o, d in super().hand_rays()]

    # ---- half a millisecond --------------------------------------------------------------------------------------
    def _inputs(self):
        t = self.fw.time_ms()
        lib = self.fw.lib
        lib.msim_set_input(M.BUTTON, 0 if t < self.button_until else 1)
        self._look(t)
        self.fed = {}
        for name, counts in self.ir_counts().items():
            pin, emitter, _, _ = M.IR_SENSORS[name]
            dark = M.IR_DARK + self.rng.gauss(0.0, M.IR_NOISE)
            self.fed[f'ir_{name}'] = (int(round(dark + counts + self.rng.gauss(0.0, M.IR_NOISE))), int(round(dark)))
            lib.msim_set_analog(pin, emitter, *self.fed[f'ir_{name}'])

    def step(self):
        """One millisecond: two half-millisecond steps."""
        for _ in range(2):
            self._inputs()
            t = self.fw.time_ns()
            if self.fw.run_until(t - t % STEP_NS + STEP_NS):
                return self.fw.state
            self._drive()
            self._step()
        return self.fw.state

    def signals(self):
        """What its firmware was given and gave back, its last millisecond (--trace: ratasim/trace.py)."""
        fed = dict(getattr(self, 'fed', {}))
        fed.update({f'steps_{s}': self.fw.lib.msim_steps(i) for i, s in enumerate('lr')})
        fed['enabled'] = self.fw.lib.msim_enabled()
        return fed

    def leds(self):
        """Its red (bit 0) and green (bit 1) LEDs."""
        lib = self.fw.lib
        return lib.msim_pin(M.RED_LED) | lib.msim_pin(M.GREEN_LED) << 1

    def led(self):
        bits = self.leds()
        return (1.0, 0.15, 0.1) if bits & 1 else (0.2, 1.0, 0.3) if bits & 2 else (0.0, 0.0, 0.0)
