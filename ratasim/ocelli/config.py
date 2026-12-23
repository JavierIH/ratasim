"""Ocelli's constants: its firmware's (program/mouse_program: global.c, main.c, stm32f4xx_it.c), its board's (its
KiCad file, circuit_diagram/ocelli), its motors' datasheet (FAULHABER 0816 K 003 SR) and what its maker wrote on RT
Corporation's blog (自作マイクロマウス研修（鍬形）, parts 2 and 4: its gears, its tyres, its height); what none of them
gives is assumed, and said so.

Its board in KiCad faces +x; its turning centre (the middle of its two wheels on each side, its IMU's place) is at
(144, 100.45). The robot's frame: x right, y forward, z up from the floor (mm):

    x_robot = y_kicad - 100.45          y_robot = x_kicad - 144
"""
import math
import os
import re

from .. import paths

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, 'build')
OCELLI_DIR = os.environ.get('OCELLI_DIR', os.path.join(paths.EXTERNAL, 'ocelli'))
KICAD_PCB = os.path.join(OCELLI_DIR, 'circuit_diagram', 'ocelli', 'ocelli.kicad_pcb')
FW_SRC = os.path.join(OCELLI_DIR, 'program', 'mouse_program', 'Core')
ORIGIN_KICAD = (144.0, 100.45)


def to_robot(kx, ky):
    return ky - ORIGIN_KICAD[1], kx - ORIGIN_KICAD[0]


# ---- Its body (its maker's blog, part 4; its KiCad file) ---------------------------------------------------------------
BOARD_Z_MM = 1.5                    # its board's bottom over the floor (地上高 1.5 mm)
BOARD_THICK_MM = 1.2                # (基板厚さ 1.2 mm; its KiCad file's 1.6 is not what was made)
BOARD_TOP_MM = BOARD_Z_MM + BOARD_THICK_MM
REAR_EDGE_KX = 109.0                # its board's rear edge: behind it in its KiCad file, its two encoder boards' blanks
MASS_KG = 0.050                     # assumed: what its maker took for his motor's sums (part 2), not weighed
COM_MM = (0.0, 0.0, 6.0)            # assumed: between its wheels (its maker put its heavy parts at its turning centre)
INERTIA = (2.7e-5, 1.3e-5, 3.9e-5)  # assumed: a 80 x 55 x 8 mm board of its mass (about x, y, z)

# ---- Its wheels: four, two a side, each pair on one motor (skid steer; its maker's blog, parts 1, 2, 4) ---------------
WHEEL_RADIUS_MM = 0.01309 / 2 * 1000    # its firmware's TIRE_DIAMETER (global.c), 13.09 mm (its blog: 13)
WHEEL_Y_MM = 7.75                   # each wheel's axle this far ahead or behind its motor's (its gears' centres)
WHEEL_X_MM = 26.8                   # assumed: its tyres in its board's notches, their outer faces at its widest
TYRE_W_MM = 4.4                     # assumed (its photo): the HM-StarterKit's tyre
TYRE_FRICTION = 0.9                 # assumed: rubber on a maze's floor
GEAR = 38 / 13                      # its pinion's 13 teeth, each wheel's 38 (module 0.3)
GEAR_EFFICIENCY = 0.9               # assumed: spur gears
MOTOR_Z_MM = BOARD_TOP_MM + 0.1 + 4.0   # its motors over its board (a 0.1 mm gap), 8 mm across
MOTOR_X_MM = (2.5, 18.5)            # assumed: each motor's body from its centre line out (16 mm long)

# ---- Its motors: FAULHABER 0816 K 003 SR (its datasheet, 22 deg C, 3 V); its DRV8835 ------------------------------------
MOTOR_R_OHM = 5.4
MOTOR_K = 2.11e-3                   # N m / A (and V s / rad: its kE, 0.221 mV a rpm)
MOTOR_FRICTION_NM = 0.034e-3
ROTOR_INERTIA = 0.051e-7            # kg m^2 (0.051 g cm^2)
DRIVER_R_OHM = 0.3                  # assumed: its DRV8835's high and low sides on (its datasheet: 305 mOhm at 5 V)
BATTERY_V = 3.9                     # assumed: a charged 1S LiPo (its firmware stops it under 3.5 V)

# ---- Its sensors: emitter OS5RKA5111A (a red LED), phototransistor ST-1KL3A, a pair each ---------------------------------
# name: (its emitter's footprint, its index in the firmware: 0 FL, 1 L, 2 R, 3 FR)
IR_PARTS = {'FL': ('D5', 0), 'L': ('D2', 1), 'R': ('D1', 2), 'FR': ('D3', 3)}
LED_TIP = (1.27, 9.87)              # its LED's dome's tip in its footprint (LED_D5.0mm_Horizontal_O1.27mm_Z3.0mm)
IR_Z_MM = BOARD_TOP_MM + 3.0        # its axis 3 mm over its board (Z3.0mm)
IR_HALF_DEG = 7.5                   # assumed: its spot's half-intensity half angle
# What each reads (V, lit less dark): light at d mm A / d^2 (and its incidence's cosine: ratasim/ir.py; KOGUMA's
# measured sensors fall as d^-1.8 to d^-2.1 over 100-200 mm). Its sides' A from their references, the robot centred
# (global.c: SENSOR_L_REF, SENSOR_R_REF; its wall control holds them), 3.45 and 2.38 times their thresholds
# (SENSOR_L_TH, SENSOR_R_TH). Its fronts' A from their thresholds (SENSOR_FL_TH, SENSOR_FR_TH): at the far wall of
# the cell it enters (where its search reads it: set_wall at the cell's edge) they read their thresholds times the
# mean of its sides' margins (2.9); then both together read 0.73 V there, its firmware's front wall (its wall control
# off over 3 x their thresholds' sum: 0.75 V). The same parts and circuits as its sides: no measure of theirs.
SIDE_REF_V = {'L': 0.345, 'R': 0.238}
TH_V = {'FL': 0.12, 'L': 0.1, 'R': 0.1, 'FR': 0.13}
IR_DARK = 30.0                      # assumed: counts with its emitter off
IR_NOISE = 2.0                      # assumed: counts rms
GYRO_NOISE_DPS = 0.41               # ICM-20649's 0.0175 dps/sqrt(Hz) over its 1.125 kHz output's band
GYRO_BIAS_DPS = 0.2                 # assumed (its firmware takes its offset again before each turn)


def _footprints():
    text = open(KICAD_PCB, encoding='utf-8').read()
    out = {}
    for m in re.finditer(r'\(footprint "[^"]+"(.*?)\n  \)', text, re.S):
        body = m.group(1)
        ref = re.search(r'\(fp_text reference "([^"]+)"', body)
        at = re.search(r'\n    \(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)', body)
        if ref and at:
            out[ref.group(1)] = (float(at.group(1)), float(at.group(2)), float(at.group(3) or 0.0))
    return out


def footprints(refs):
    """{reference: (x, y, rotation)} of these footprints on its board (KiCad's frame)."""
    fps = _footprints()
    return {r: fps[r] for r in refs if r in fps}


def part_cylinder(x, y, rot, radius, u, v_range, z):
    """A black cylinder along a footprint's local +v (its LED-like parts' body), as MuJoCo XML (mm in, m out)."""
    a = math.radians(rot)
    ends = [to_robot(x + u * math.cos(a) + v * math.sin(a), y - u * math.sin(a) + v * math.cos(a)) for v in v_range]
    (x0, y0), (x1, y1) = ends
    return (f'<geom class="ocvisual" type="cylinder" fromto="{x0 / 1000:.6g} {y0 / 1000:.6g} {z / 1000:.6g} '
            f'{x1 / 1000:.6g} {y1 / 1000:.6g} {z / 1000:.6g}" size="{radius / 1000:.6g}" rgba="0.08 0.08 0.09 1"/>')


def ir_sensors():
    """{name: (index, (x, y) mm, axis deg)} in the robot frame: each emitter's tip and axis, from its footprint."""
    fps = _footprints()
    out = {}
    for name, (ref, index) in IR_PARTS.items():
        x, y, rot = fps[ref]
        a = math.radians(rot)
        u, v = LED_TIP
        tip = to_robot(x + u * math.cos(a) + v * math.sin(a), y - u * math.sin(a) + v * math.cos(a))
        out[name] = (index, tip, rot)       # its local +v as an angle in the robot frame is its rotation
    return out


# ---- Its start (main.c): switched on, SW0 (mode up) to its mode, SW1 starts it after 4 s of its LEDs lit ----------------
MODES = {1: 'search to (2, 5) at 0.3 m/s', 2: 'search to (0, 5) at 0.3 m/s', 3: 'search to (7, 7) at 0.7 m/s',
         4: 'search to (7, 7) at 1.0 m/s', 5: 'search to (7, 7) at 1.2 m/s', 6: 'five cells straight at 0.3 m/s',
         7: 'four turns left on the spot', 8: 'four turns right on the spot', 9: 'three and a half cells at 0.3 m/s',
         10: 'three and a half cells at 0.3 m/s, not stopping'}
GOALS = {1: (2, 5), 2: (0, 5), 3: (7, 7), 4: (7, 7), 5: (7, 7)}


def start(mode=3):
    """Its maker's start: in the start cell, switched on (its gyro's offset taken still), SW0 pressed until its
    LEDs show the mode, SW1: its LEDs lit 4 s, then it goes."""
    steps = [('say', 'switched on in the start cell'), ('wait', 1000)]
    for k in range(mode):
        steps += [('press', 'sw0', 150), ('wait', 850)]
    return steps + [('say', f'mode {mode} on its LEDs: SW1 ({MODES[mode]})'), ('press', 'sw1', 150), ('wait', 4300)]
