"""Bulebule simulated: MuJoCo physics, its motors, encoders, gyro and IR pairs around its firmware (bulebule/fw,
through ctypes). Every millisecond: inputs to the chip (encoders, each phototransistor's input dark and what its
emitter adds, the gyro's rate, the button), 1 ms of firmware (16 of its emitters' timer interrupts, SysTick, then its
main loop until it waits), its motor driver's inputs to torques, two physics steps of 0.5 ms.

Its IR pairs: the light its emitter adds is its own calibration inverted (config.py) for the distance its firmware
would give the beam's hits (five rays across the beam), with noise; its emitters lit by its own pins, so a reading
taken with the emitter off is dark.
"""
import ctypes as C
import math
import os
import random

import mujoco
import numpy as np

from .. import config as RC
from ..motor import DCMotor
from ..model import MM
from ..start import back_mm
from ..fwlib import FirmwareLib, make
from ..body import MazeBody
from . import config as B
from . import model

FW_DIR = os.path.join(B.HERE, 'fw')

# Its motors (ratasim/motor.py)
MOTOR = DCMotor(ke=B.MOTOR_KE, r_ohm=B.MOTOR_R_OHM, gear=B.GEAR, efficiency=B.GEAR_EFFICIENCY,
                friction_nm=B.MOTOR_FRICTION_NM)
FLASH_FILE = os.path.join(B.BUILD, 'flash.bin')         # its maze's flash page between runs
RAYS = np.arange(-2, 3)                                 # its beam's rays, in sigmas of its profile
RAY_WEIGHTS = np.exp(-0.5 * RAYS ** 2) / np.exp(-0.5 * RAYS ** 2).sum()


def build():
    return make(FW_DIR, os.path.join(B.BUILD, 'libbulebulefw.so'), f'BULEBULE_DIR={B.BULEBULE_DIR}')


class BFirmware(FirmwareLib):
    """One boot of its firmware: its own copy of the library (its statics start from zero, as on the chip)."""

    def __init__(self, lib_path, flash_file=FLASH_FILE):
        super().__init__(lib_path)
        lib = self.lib
        lib.bsim_step.restype = C.c_uint8
        lib.bsim_time_ms.restype = C.c_uint32
        lib.bsim_leds.restype = C.c_uint8
        lib.bsim_speaker.restype = C.c_uint8
        lib.bsim_set_encoders.argtypes = [C.c_int32, C.c_int32]
        lib.bsim_set_ir.argtypes = [C.c_uint8, C.c_uint16, C.c_uint16]
        lib.bsim_set_gyro.argtypes = [C.c_int16]
        lib.bsim_set_battery.argtypes = [C.c_uint16]
        lib.bsim_set_button.argtypes = [C.c_uint8]
        lib.bsim_get_motors.argtypes = [C.POINTER(C.c_int16), C.POINTER(C.c_int16), C.POINTER(C.c_uint8), C.POINTER(C.c_uint8)]
        lib.bsim_flash.restype = C.POINTER(C.c_uint8)
        lib.bsim_flash_bytes.restype = C.c_uint32
        lib.bsim_flash_erases.restype = C.c_uint32
        lib.bsim_uart_rx.argtypes = [C.c_char_p, C.c_uint32]
        lib.bsim_uart_tx.argtypes = [C.c_char_p, C.c_uint32]
        lib.bsim_uart_tx.restype = C.c_uint32
        self._l, self._r, self._on_l, self._on_r = C.c_int16(), C.c_int16(), C.c_uint8(), C.c_uint8()
        self._buf = C.create_string_buffer(1 << 16)
        self.flash_file = flash_file
        self.state = 0

    def boot(self):
        if not self.lib.bsim_boot():
            raise RuntimeError('bsim_boot failed (its flash page could not be mapped at 0x0020FC00)')

    def flash(self):
        n = self.lib.bsim_flash_bytes()
        return C.cast(self.lib.bsim_flash(), C.POINTER(C.c_uint8 * n)).contents

    def load_flash(self):
        page = self.flash()
        data = open(self.flash_file, 'rb').read() if self.flash_file and os.path.exists(self.flash_file) else b''
        page[:] = list(data[:len(page)].ljust(len(page), b'\xff'))

    def save_flash(self):
        if self.flash_file:
            os.makedirs(os.path.dirname(os.path.abspath(self.flash_file)), exist_ok=True)
            open(self.flash_file, 'wb').write(bytes(self.flash()))

    def maze_saved(self):
        return any(b != 0xFF for b in self.flash())

    def flash_erases(self):
        """How many times its firmware erased its maze's page (it does before each save)."""
        return self.lib.bsim_flash_erases()

    def step(self, enc, ir, gyro, button):
        """enc: (left, right) counts; ir: [(dark, lit)] by sensor id; gyro: LSB. One ms; returns the duties (-1..1)
        and whether each side's driver is on."""
        lib = self.lib
        lib.bsim_set_encoders(*enc)
        for k, (dark, lit) in enumerate(ir):
            lib.bsim_set_ir(k, dark, lit)
        lib.bsim_set_gyro(gyro)
        lib.bsim_set_button(button)
        self.state = lib.bsim_step()
        lib.bsim_get_motors(C.byref(self._l), C.byref(self._r), C.byref(self._on_l), C.byref(self._on_r))
        return (self._l.value / B.PWM_PERIOD, self._r.value / B.PWM_PERIOD,
                bool(self._on_l.value), bool(self._on_r.value))

    def time_ms(self):
        return self.lib.bsim_time_ms()

    def leds(self):
        return self.lib.bsim_leds()

    def send(self, text):
        data = text.encode()
        self.lib.bsim_uart_rx(data, len(data))

    def received(self):
        n = self.lib.bsim_uart_tx(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class BRobot(MazeBody):
    IR_SENSORS = model.ir_sensors()
    IR_AXIS = 2
    # its tail 0.5 mm off the wall's face (as its firmware starts: MOUSE_START_SHIFT)
    START_BACK_MM = RC.CELL_MM / 2 - B.WALL_WIDTH / 2 - B.TAIL - 0.5
    START_Z_M = 0.0002
    IR_FAR_MM = B.IR_FAR_MM
    HAND_MM = 10.0          # its front sensors 66 mm apart look 10 deg out: a palm close enough for both

    def __init__(self, maze, seed=0, battery_v=B.BATTERY_V, flash_file=FLASH_FILE, erase=False):
        self._load(maze, model.scene_xml(maze))
        self.rng = random.Random(seed)
        self.r = B.WHEEL_RADIUS * MM
        self.button_until = 0
        self.put_down((0, 0), 0.0)
        self.fw = BFirmware(build(), flash_file)
        self.fw.lib.bsim_set_battery(int(round(min(battery_v / 2, 3.3) / 3.3 * 4095)))    # its divider by 2
        self.fw.boot()
        if erase:
            self.fw.flash()[:] = [0xFF] * len(self.fw.flash())
        else:
            self.fw.load_flash()

    # ---- the operator ------------------------------------------------------------------------------------------
    def press(self, button='user', ms=150):
        """Its user button (PA12) held for ms."""
        if button != 'user':
            raise ValueError('Bulebule has one button: user')
        self.button_until = self.fw.time_ms() + ms

    def send(self, line):
        """A line typed in a terminal connected to it over Bluetooth (its commands end with a NUL)."""
        self.fw.send(line + '\0')

    def lift(self):
        raise ValueError('Bulebule is started on the floor')

    def put_down(self, cell=(0, 0), heading_deg=0.0):
        """MazeBody's, its position summed in metres (MazeBody sums in mm: the last bit of its start differs, and so
        its whole run, bit for bit: kept as its reference has it)."""
        back = back_mm(self.model, self.data, self.body, self.START_BACK_MM)
        h = math.radians(heading_deg)
        q = self.data.qpos
        a = self.free_qpos
        q[a:a + 3] = ((cell[0] + 0.5) * RC.CELL_MM * MM + math.sin(h) * back * MM,
                      (cell[1] + 0.5) * RC.CELL_MM * MM - math.cos(h) * back * MM, self.START_Z_M)
        q[a + 3:a + 7] = (math.cos(h / 2), 0, 0, math.sin(h / 2))
        self.data.qvel[self.free_dof:self.free_dof + 6] = 0
        mujoco.mj_forward(self.model, self.data)

    # ---- sensors -----------------------------------------------------------------------------------------------
    def beam_m(self, name):
        """Each of the beam's rays as the distance its firmware's calibration gives for that length of beam (m): as
        it was calibrated, the sides facing a side wall (to its face, from the robot's axis), the fronts facing a
        front wall (to its middle, from its position's point) (config.py); and its incidence's cosine over its
        calibration's."""
        _, (x, y, _), deg = self.IR_SENSORS[name]
        if name in ('SL', 'SR'):
            base, along = abs(x), abs(math.cos(math.radians(deg)))
        else:
            base, along = y - B.REFERENCE_Y + B.WALL_WIDTH / 2, math.sin(math.radians(deg))
        rays = self.hits.fan(self.sites[name], tuple(deg + k * B.IR_BEAM_DEG for k in RAYS))
        return [(max(base + min(mm, B.IR_FAR_MM) * along, 1.0) * MM, (cos if mm < B.IR_FAR_MM else 1.0) / along)
                for mm, cos in zip(*rays)]

    def light(self, name):
        """The light its emitter adds: its calibration's for each ray's distance, by its incidence's cosine against its
        calibration's (a matte wall's), the beam's mean (a wall that fills it reads as its calibration says, a post
        that fills part of it less, a wall seen aslant less)."""
        a, b = B.SENSOR_AB[name]
        return float(np.dot(RAY_WEIGHTS, [math.exp(min(a / (d + b), 8.4)) * cos for d, cos in self.beam_m(name)]))

    def distance_m(self, name):
        """What its firmware reads now, without noise (m)."""
        a, b = B.SENSOR_AB[name]
        return a / math.log(max(self.light(name), 1.0)) - b

    def ir(self):
        """[(dark, lit)] by sensor id: the input with its emitter off, and the light its emitter adds."""
        out = []
        for name, (_, _, _) in self.IR_SENSORS.items():
            light = self.light(name) * (1 + self.rng.gauss(0.0, B.IR_NOISE))
            dark = B.IR_DARK + self.rng.gauss(0.0, 3.0)
            out.append((max(0, min(4095, int(round(dark)))), max(0, int(round(light)))))
        return out

    def gyro(self):
        w = self.data.qvel[self.free_dof + 5]                        # rad/s about z, counter-clockwise
        v = math.degrees(w) * B.GYRO_LSB_PER_DPS + self.rng.gauss(0.0, B.GYRO_NOISE_LSB)
        return max(-32768, min(32767, int(round(v))))

    def encoders(self):
        q = self.data.qpos
        return tuple(int(math.floor(q[self.wheel_qpos[s]] / (2 * math.pi) * B.COUNTS_PER_REV * B.GEAR))
                     for s in 'lr')

    # ---- one millisecond ---------------------------------------------------------------------------------------
    def _torque(self, s, duty, on):
        w = self.data.qvel[self.wheel_dof[s]]
        return MOTOR.torque(duty, B.MOTOR_DRIVER_V, w) if on else MOTOR.coast(w, efficiency=True)

    def signals(self):
        """What its firmware was given and gave back, its last millisecond (--trace: ratasim/trace.py)."""
        return getattr(self, 'fed', {})

    def step(self):
        t = self.fw.time_ms()
        self._look(t)
        enc, ir, gyro = self.encoders(), self.ir(), self.gyro()
        dl, dr, on_l, on_r = self.fw.step(enc, ir, gyro, t < self.button_until)
        self.fed = dict(duty_l=dl if on_l else float('nan'), duty_r=dr if on_r else float('nan'), enc_l=enc[0],
                        enc_r=enc[1], gyro_lsb=gyro, **{f'ir_{n}': v for n, v in zip(self.IR_SENSORS, ir)})
        self.data.ctrl[self.act['l']] = self._torque('l', dl, on_l)
        self.data.ctrl[self.act['r']] = self._torque('r', dr, on_r)
        mujoco.mj_step(self.model, self.data, nstep=2)
        return self.fw.state
