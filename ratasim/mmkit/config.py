"""The MMkit's constants (UTAD and Globaltronic's stepper mouse) running the PORTed micromouse firmware (Peter Harrison,
MIT; the submodule external/ported-micromouse): what its firmware says (src/parameters.h, hardware.h), what its
repository's photo and block diagram show (doc/MMKit-micromouse.jpg, MMkit-block-diagram.png), what micromouseonline
says of it (it fits in 10 x 8 cm, four NiMH cells and a boost to 7.4 V); the rest assumed, and said so. The kit's own
design is not published: nothing of it is used, its model is ours.

The robot's frame: x right, y forward, z up from the floor (mm), its origin between its wheels on the floor.
"""
import os

from .. import paths

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, 'build')
PORTED_DIR = os.path.join(paths.EXTERNAL, 'ported-micromouse')

# ---- Its wheels and motors (parameters.h: steps, half steps, a 200-step motor on each wheel) --------------------------
STEPS_PER_METRE = 8248 / 2          # each wheel's half steps a metre (its STEPS_FOR_ONE_METER: both wheels')
STEPS_PER_TURN = 2303 / 2           # each wheel's half steps a turn of the robot (STEPS_FOR_360DEG)
FULL_STEPS_PER_REV = 200            # a 1.8 deg stepper on each wheel, no gears (its half steps: 400 a wheel's turn)
WHEEL_RADIUS_MM = 400 / STEPS_PER_METRE * 1000 / (2 * 3.141592653589793)       # 15.44 mm
TRACK_MM = STEPS_PER_TURN / STEPS_PER_METRE * 1000 / 3.141592653589793           # 88.9 mm
TYRE_W_MM = 9.0                     # its photo: three O-rings on each wheel
MOTOR_TORQUE_NM = 0.015             # assumed: a 20 mm stepper's holding torque at its DRV8834's current; past half
                                    # a full step behind (its rotor 50 pole pairs: 3.6 deg) it slips: steps lost
MOTOR_DAMPING = 0.003               # assumed: N m s/rad, its rotor against its field's speed (a third of critical)
ROTOR_INERTIA = 2.0e-7              # assumed: kg m^2
TYRE_FRICTION = 1.0                 # assumed: rubber O-rings on a maze's floor
MICROSTEP_UNITS = 32                # mchip.cpp counts steps in 1/32 of a full step

# ---- Its body (assumed from its photo, within micromouseonline's 10 x 8 cm) --------------------------------------------
MASS_KG = 0.25                      # assumed: four AA NiMH cells (about 110 g), two steppers, its board and wheels
COM_MM = (0.0, 0.0, 14.0)
INERTIA = (2.4e-4, 1.6e-4, 3.6e-4)  # assumed: about x, y, z
BOARD_Y_MM = (-43.5, 56.0)          # its board from its tail to its nose (its tail 43.5 mm behind its axle: below,
                                    # 0.5 mm off the back wall)
BOARD_W_MM = 78.0                   # between its wheels
BOARD_Z_MM = 3.4                    # its board's bottom over the floor; its skids under its ends
BOARD_THICK_MM = 1.6
BOARD_TOP_MM = BOARD_Z_MM + BOARD_THICK_MM
MOTOR_SIDE_MM = 20.0                # its two steppers back to back on its axle (its photo)
# Its start (mouse.cpp: a hand start moves 40 mm "to the cell centre"): its tail against the back wall, its axle
# 40 mm behind the cell's centre
START_BACK_MM = 40.0

# ---- Its sensors (hardware.h): an emitter pin and an analog input each; positions and axes assumed (its photo) ----------
# name: (its input pin (A0..A3: 18..21), its emitter's pin, (x, y) mm, axis deg from +x)
IR_SENSORS = {
    'LF': (18, 7, (-14.0, 54.0), 90.0),
    'RF': (19, 4, (14.0, 54.0), 90.0),
    'LD': (20, 5, (-28.0, 46.0), 135.0),
    'RD': (21, 6, (28.0, 46.0), 45.0),
}
IR_Z_MM = BOARD_TOP_MM + 4.0
IR_HALF_DEG = 10.0                  # assumed: its spot's half-intensity half angle
# What each reads (10-bit counts, lit less dark): light A / d^2 and its incidence's cosine (ratasim/ir.py). Its
# makers' calibrations (parameters.h) give A: its diagonals read LD_CAL, RD_CAL (150) with the robot centred in a cell
# between walls (its note: there they see the front wall too, which a calibration leaves out); its fronts LF_CAL 190,
# RF_CAL 165 with its tail against the cell's back wall (its start).
CAL = {'LD': 150, 'RD': 150, 'LF': 190, 'RF': 165}
IR_DARK = 20                        # assumed
IR_NOISE = 2.0                      # assumed: counts rms

# ---- Its pins (hardware.h) -------------------------------------------------------------------------------------------
BUTTON, SEL1, RED_LED, GREEN_LED = 2, 3, 13, 17

# ---- Its start (ui.cpp: doButton, waitForStart) -----------------------------------------------------------------------
# Its selector's SEL1 high: mouseRunMaze (its search to its goal and back, its run with turns on the spot, its run with
# smooth turns, a hand in front of its right front sensor before each); low: its search there and back only.


def start(run=True):
    """Switched on in the start cell, its tail against the back wall; its selector set; its button pressed (it
    blinks, waiting); a hand in front of its right front sensor, then away: it goes."""
    return [('say', 'switched on in the start cell, its tail against the back wall'), ('wait', 1000),
            ('switches', 1 if run else 0),
            ('say', f'selector: {"run the maze (search, then its two runs)" if run else "search only"}; its button'),
            ('press', 'button', 200), ('wait', 1000),
            ('say', 'a hand in front of its right front sensor, then away: it goes'), ('hand', ['RF'], 400),
            ('wait', 600)]


def hand_start():
    """Before each of its runs: a hand in front of its right front sensor, then away."""
    return [('say', 'a hand in front of its right front sensor, then away: its next run'), ('hand', ['RF'], 400),
            ('wait', 600)]
