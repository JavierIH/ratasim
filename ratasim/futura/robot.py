"""Futura simulated: MuJoCo physics, its motors, encoders, IR pairs and gyro around its firmware (its kit's template
and its page's controller sample, futura/fw, through ctypes). Every millisecond: inputs to the chip (what the encoders
counted, the phototransistors' inputs lit and dark, the gyro, the battery), 1 ms of its firmware (main() until the
millisecond, then SysTick's interrupt), its PWM to motor torques, two physics steps of 0.5 ms.

Its IR pairs: each phototransistor's input with its emitter lit is IR_K over the square of the distance to the wall
along its beam (three rays across it, their harmonic mean), with noise, over the dark input (config.py: assumed).
"""
import ctypes as C
import math
import os
import random


from ..model import MM
from ..fwlib import FirmwareLib, make
from ..motor import DCMotor
from ..body import MazeBody
from . import config as F
from . import model

FW_DIR = os.path.join(F.HERE, 'fw')
LIB = os.path.join(F.BUILD, 'libfuturafw.so')
PORTS = 'ABCD'

# Its motors (ratasim/motor.py)
MOTOR = DCMotor(ke=F.MOTOR_KE, r_ohm=F.MOTOR_R_OHM, gear=F.GEAR, efficiency=F.GEAR_EFFICIENCY,
                friction_nm=F.MOTOR_FRICTION_NM)


def build():
    """Its firmware as a library: its files downloaded first (once)."""
    F.download()
    return make(FW_DIR, LIB, f'FUTURA_DIR={F.PROJECT}')


class FFirmware(FirmwareLib):
    """One boot of its firmware: its own copy of the library (its statics start from zero, as on the chip)."""

    def __init__(self, lib_path):
        super().__init__(lib_path)
        lib = self.lib
        lib.fsim_step.restype = C.c_uint8
        lib.fsim_time_ms.restype = C.c_uint32
        lib.fsim_leds.restype = C.c_uint16
        lib.fsim_buzzer.restype = C.c_uint8
        lib.fsim_set_ir.argtypes = [C.c_uint8, C.c_int8, C.c_uint8, C.c_uint16, C.c_uint16]
        lib.fsim_set_adc.argtypes = [C.c_uint8, C.c_uint16]
        lib.fsim_add_encoders.argtypes = [C.c_int32, C.c_int32]
        lib.fsim_get_pwm.argtypes = [C.POINTER(C.c_int32), C.POINTER(C.c_int32), C.POINTER(C.c_uint32)]
        lib.fsim_uart_tx.argtypes = [C.c_char_p, C.c_uint32]
        lib.fsim_uart_tx.restype = C.c_uint32
        self._l, self._r, self._period = C.c_int32(), C.c_int32(), C.c_uint32()
        self._buf = C.create_string_buffer(1 << 16)
        self._dots = (C.c_uint8 * 20)()
        font = (C.c_uint8 * (128 * 5)).in_dll(lib, 'fontTable')       # its display's font (matrixDisplay.c)
        self._chars = {}
        for ch in range(127, 31, -1):
            self._chars.setdefault(bytes(font[ch * 5:ch * 5 + 5]), chr(ch))
        self.state = 0
        if not lib.fsim_boot():
            raise RuntimeError('fsim_boot failed')

    def step(self, enc, ir):
        """enc: what the wheels counted this ms (left, right); ir: {name: (lit, dark)} counts. One ms; returns the
        duties (-1..1)."""
        lib = self.lib
        lib.fsim_add_encoders(*enc)
        for name, (lit, dark) in ir.items():
            ch, (port, pin) = F.IR_CHANNELS[name]
            lib.fsim_set_ir(ch, PORTS.index(port), pin, lit, dark)
        self.state = lib.fsim_step()
        lib.fsim_get_pwm(C.byref(self._l), C.byref(self._r), C.byref(self._period))
        period = self._period.value or F.PWM_PERIOD
        return self._l.value / period, self._r.value / period

    def time_ms(self):
        return self.lib.fsim_time_ms()

    def leds(self):
        return self.lib.fsim_leds()

    def buzzing(self):
        return bool(self.lib.fsim_buzzer())

    def display(self):
        """The four characters on its HCMS-2903, read back through its font ('?' a column pattern not in it)."""
        self.lib.fsim_display(self._dots)
        dots = bytes(self._dots)
        return ''.join(self._chars.get(dots[k:k + 5], '?') for k in range(0, 20, 5))

    def received(self):
        n = self.lib.fsim_uart_tx(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class FRobot(MazeBody):
    IR_SENSORS = F.IR_SENSORS
    IR_AXIS = 1
    IR_FAR_MM, IR_SPREAD_DEG = F.IR_FAR_MM, F.IR_SPREAD_DEG
    START_Z_M = -F.GROUND_Z_MM * MM + 0.0002   # the middle of its axle on the cell's centre

    def __init__(self, maze, seed=0, battery_v=F.BATTERY_V):
        self._load(maze, model.scene_xml(maze))
        self.rng = random.Random(seed)
        self.battery_v = battery_v
        self.fw = FFirmware(build())
        self.fw.lib.fsim_set_adc(F.ADC_BATTERY, int(round(battery_v * F.BATTERY_COUNTS_PER_V)))
        self.fw.lib.fsim_set_adc(F.ADC_VREF, self._counts(1.21))
        self.enc_counted = {s: 0 for s in 'lr'}

    @staticmethod
    def _counts(volts):
        return int(round(min(max(volts, 0.0), 3.3) / 3.3 * F.ADC_FULL))

    # ---- the operator ------------------------------------------------------------------------------------------
    def press(self, button, ms=100):
        raise ValueError("Futura's firmware does nothing with its buttons (their handlers are empty)")

    def send(self, line):
        raise ValueError("Futura's firmware reads nothing from its serial port")

    # ---- sensors -----------------------------------------------------------------------------------------------
    def ir(self):
        out = {}
        for name in F.IR_SENSORS:
            d = self.spot_mm(name)
            lit = F.IR_AMBIENT + (F.IR_K / (d * d) if d < F.IR_FAR_MM else 0.0) + self.rng.gauss(0.0, F.IR_NOISE)
            dark = F.IR_AMBIENT + self.rng.gauss(0.0, F.IR_NOISE)
            out[name] = (max(0, min(F.ADC_FULL, int(round(lit)))), max(0, min(F.ADC_FULL, int(round(dark)))))
        return out

    def encoders(self):
        """What each encoder counted since the last call (forward positive)."""
        q = self.data.qpos
        out = []
        for s in 'lr':
            total = math.floor(q[self.wheel_qpos[s]] / (2 * math.pi) * F.ENCODER_COUNTS_PER_REV)
            out.append(total - self.enc_counted[s])
            self.enc_counted[s] = total
        return tuple(out)

    def gyro_counts(self):
        """Its LY3200ALH's output (its yaw rate, counter-clockwise positive), with noise."""
        dps = math.degrees(self.data.qvel[self.free_dof + 5])
        return self._counts(F.GYRO_ZERO_COUNTS / F.ADC_FULL * 3.3 + F.GYRO_V_PER_DPS * dps + self.rng.gauss(0.0, 0.001))

    # ---- one millisecond ---------------------------------------------------------------------------------------
    def _torque(self, s, duty):
        return MOTOR.torque(duty, self.battery_v, self.data.qvel[self.wheel_dof[s]])

    def signals(self):
        """What its firmware was given and gave back, its last millisecond (--trace: ratasim/trace.py)."""
        return getattr(self, 'fed', {})

    def step(self):
        t = self.fw.time_ms()
        self._look(t)
        gyro = self.gyro_counts()
        self.fw.lib.fsim_set_adc(F.ADC_GYRO, gyro)
        enc, ir = self.encoders(), self.ir()
        dl, dr = self.fw.step(enc, ir)
        self.fed = dict(duty_l=dl, duty_r=dr, enc_l=enc[0], enc_r=enc[1], gyro_adc=gyro,
                        **{f'ir_{n}': v for n, v in ir.items()})
        self.data.ctrl[self.act['l']] = self._torque('l', dl)
        self.data.ctrl[self.act['r']] = self._torque('r', dr)
        for _ in range(2):
            self._step()
        return self.fw.state
