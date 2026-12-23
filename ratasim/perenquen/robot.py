"""Perenquen simulated: MuJoCo physics, its motors, encoders and IR pairs around its firmware (perenquen/fw, through
ctypes). Every millisecond: inputs to the chip (encoders, the phototransistors' inputs lit and dark, the battery),
1 ms of its firmware (four Timer1 periods: its scheduler, its control system every 1 ms; its command line or wall
follower between them), its PWM to motor torques, two physics steps of 0.5 ms.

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
from . import config as P
from . import model

FW_DIR = os.path.join(P.HERE, 'fw')

# Its motors (ratasim/motor.py)
MOTOR = DCMotor(ke=P.MOTOR_KE, r_ohm=P.MOTOR_R_OHM, gear=P.GEAR, efficiency=P.GEAR_EFFICIENCY,
                friction_nm=P.MOTOR_FRICTION_NM)


def build():
    return make(FW_DIR, os.path.join(P.BUILD, 'libperenquenfw.so'), f'PERENQUEN_DIR={P.PERENQUEN_DIR}',
                f'AVERSIVE_DIR={P.AVERSIVE_DIR}')


class PFirmware(FirmwareLib):
    """One boot of its firmware: its own copy of the library (its statics start from zero, as on the chip)."""

    def __init__(self, lib_path):
        super().__init__(lib_path)
        lib = self.lib
        lib.psim_step.restype = C.c_uint8
        lib.psim_time_ms.restype = C.c_uint32
        lib.psim_leds.restype = C.c_uint8
        lib.psim_set_ir.argtypes = [C.c_uint8, C.c_int8, C.c_uint16, C.c_uint16]
        lib.psim_set_adc.argtypes = [C.c_uint8, C.c_uint16]
        lib.psim_set_encoders.argtypes = [C.c_int32, C.c_int32]
        lib.psim_get_pwm.argtypes = [C.POINTER(C.c_int16), C.POINTER(C.c_int16), C.POINTER(C.c_uint16)]
        lib.psim_uart_rx.argtypes = [C.c_char_p, C.c_uint32]
        lib.psim_uart_tx.argtypes = [C.c_char_p, C.c_uint32]
        lib.psim_uart_tx.restype = C.c_uint32
        self._l, self._r, self._period = C.c_int16(), C.c_int16(), C.c_uint16()
        self._buf = C.create_string_buffer(1 << 16)
        self.state = 0

    def boot(self):
        if not self.lib.psim_boot():
            raise RuntimeError('psim_boot failed')

    def step(self, enc, ir):
        """enc: (left, right) counts; ir: {name: (lit, dark)} counts. One ms; returns the duties (-1..1)."""
        lib = self.lib
        lib.psim_set_encoders(*enc)
        for name, (lit, dark) in ir.items():
            ch, pin, _, _ = P.IR_SENSORS[name]
            lib.psim_set_ir(ch, pin, lit, dark)
        self.state = lib.psim_step()
        lib.psim_get_pwm(C.byref(self._l), C.byref(self._r), C.byref(self._period))
        period = self._period.value or P.PWM_PERIOD
        return self._l.value / period, self._r.value / period

    def time_ms(self):
        return self.lib.psim_time_ms()

    def leds(self):
        return self.lib.psim_leds()

    def send(self, text):
        data = text.encode()
        self.lib.psim_uart_rx(data, len(data))

    def received(self):
        n = self.lib.psim_uart_tx(self._buf, len(self._buf))
        return self._buf.raw[:n].decode(errors='replace')


class PRobot(MazeBody):
    IR_SENSORS = P.IR_SENSORS
    IR_AXIS = 3
    IR_FAR_MM, IR_SPREAD_DEG = P.IR_FAR_MM, P.IR_SPREAD_DEG
    START_Z_M = (P.WHEEL_RADIUS_MM + 0.2) * MM    # its turning centre (its front axle) on the cell's centre

    def __init__(self, maze, seed=0, battery_v=P.BATTERY_V):
        self._load(maze, model.scene_xml(maze))
        self.rng = random.Random(seed)
        self.battery_v = battery_v
        self.fw = PFirmware(build())
        self.fw.lib.psim_set_adc(P.ADC_BATTERY, self._counts(battery_v / 3))      # its 20k/10k divider
        self.fw.lib.psim_set_adc(P.ADC_GYRO_REF, self._counts(1.5))               # LY3200ALH, still
        self.fw.lib.psim_set_adc(P.ADC_GYRO, self._counts(1.5))
        self.fw.lib.psim_set_adc(P.ADC_FLASH, P.IR_AMBIENT)
        self.fw.boot()

    @staticmethod
    def _counts(volts):
        return int(round(min(volts, 3.3) / 3.3 * 1023))

    # ---- the operator ------------------------------------------------------------------------------------------
    def press(self, button, ms=100):
        raise ValueError('Perenquen is started from its command line and a hand')

    def send(self, line):
        """A line typed in the terminal connected to it over Bluetooth."""
        self.fw.send(line + '\r')

    # ---- sensors -----------------------------------------------------------------------------------------------
    def ir(self):
        out = {}
        for name in P.IR_SENSORS:
            d = self.spot_mm(name)
            lit = P.IR_AMBIENT + (P.IR_K / (d * d) if d < P.IR_FAR_MM else 0.0) + self.rng.gauss(0.0, P.IR_NOISE)
            dark = P.IR_AMBIENT + self.rng.gauss(0.0, P.IR_NOISE)
            out[name] = (max(0, min(1023, int(round(lit)))), max(0, min(1023, int(round(dark)))))
        return out

    def encoders(self):
        q = self.data.qpos      # they are on its rear axles
        return tuple(int(math.floor(q[self.wheel_qpos[f'{s}2']] / (2 * math.pi) * P.ENCODER_COUNTS_PER_REV))
                     for s in 'lr')

    # ---- one millisecond ---------------------------------------------------------------------------------------
    def _torque(self, s, duty):
        return MOTOR.torque(duty, self.battery_v, self.data.qvel[self.wheel_dof[s]])

    def signals(self):
        """What its firmware was given and gave back, its last millisecond (--trace: ratasim/trace.py)."""
        return getattr(self, 'fed', {})

    def step(self):
        t = self.fw.time_ms()
        self._look(t)
        enc, ir = self.encoders(), self.ir()
        dl, dr = self.fw.step(enc, ir)
        self.fed = dict(duty_l=dl, duty_r=dr, enc_l=enc[0], enc_r=enc[1], **{f'ir_{n}': v for n, v in ir.items()})
        self.data.ctrl[self.act['l']] = self._torque('l', dl)
        self.data.ctrl[self.act['r']] = self._torque('r', dr)
        for _ in range(2):
            self._step()
        return self.fw.state
