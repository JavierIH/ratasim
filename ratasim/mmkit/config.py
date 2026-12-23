"""The MMkit's constants (UTAD and Globaltronic's stepper mouse) running the PORTed micromouse firmware (Peter Harrison,
MIT; the submodule external/ported-micromouse): what its firmware says (src/parameters.h, hardware.h), what its
repository's photo shows, measured (doc/MMKit-micromouse.jpg: photo.py solves its camera and back-projects its points,
each with its error), its block diagram (MMkit-block-diagram.png), what micromouseonline says of it (four NiMH cells
and a boost to 7.4 V); the rest assumed, and said so. The kit's own design is not published: nothing of it is used,
its model is ours.

The robot's frame: x right, y forward, z up from the floor (mm), its origin between its wheels on the floor.
"""
import os

from .. import paths

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, 'build')
PORTED_DIR = os.environ.get('PORTED_DIR', os.path.join(paths.EXTERNAL, 'ported-micromouse'))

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

# ---- Its body --------------------------------------------------------------------------------------------------------
# Measured from its photo (python -m ratasim.mmkit.photo: its points back-projected onto its board's top, 5 mm up,
# +- 1 mm; each +- its spread): its board 97.4 mm across (its sides at +-48.7 +- 1.6), from its tail 29.5 +- 0.9 mm
# behind its axle to its front, 74 +- 2.5 mm ahead (its front corners' arcs, r 31.5 +- 4, centred at (+-17.2, 42.7):
# its front edge itself is hidden behind its battery and its sensors); its brackets' nuts at (+-41.4 +- 1.2,
# +-21.2 +- 0.6), 9.4 mm up; its top cells' axes 17.6 mm apart, centred at (-0.4, 47.3), 50.8 mm long (an AA cell's
# 50.5: a check of its scale; +- 2: their height, 30 mm, assumed). Micromouseonline's "10 x 8 cm" is not its size: 104 x 97 mm.
MASS_KG = 0.25                      # assumed: four AA NiMH cells (about 105 g; its photo: a holder for four), two
                                    # steppers, its board and wheels
# Its centre of mass from where its photo puts its parts, their masses assumed: its cells and holder (116 g) at (-0.4,
# 47, 21), its steppers (100 g) on its axle, its board (28 g) at its middle (0, 22), the rest (27 g) by its axle
COM_MM = (0.0, 22.5, 16.0)
INERTIA = (2.4e-4, 1.6e-4, 3.6e-4)  # assumed: about x, y, z
BOARD_Y_MM = (-29.5, 74.0)          # its board from its tail to its front (measured, above)
BOARD_W_MM = 97.4                   # measured, above: as wide as its wheels' outer faces
NOSE_R_MM = 31.5                    # its front corners' radius (measured, above)
WHEEL_CUT_MM = (39.0, 16.0)         # assumed: its wheels' cut-outs from x 39 out, y +-16 (its tyres +-11.4 at its
                                    # board's height, its brackets' nuts at +-21.2 on the tabs beside them)
BRACKET_NUT_MM = (41.4, 21.2, 9.4)  # measured, above
BOARD_Z_MM = 3.4                    # assumed: its board's bottom over the floor; its skids under its ends
BOARD_THICK_MM = 1.6
BOARD_TOP_MM = BOARD_Z_MM + BOARD_THICK_MM
MOTOR_SIDE_MM = 20.0                # its two steppers back to back on its axle (its photo: 21 +- 1 mm, their top
                                    # 25.5 up)
CELLS_MM = (-0.4, 47.3, 17.6)       # its battery's cells: their middle (x, y) and their axes' spacing (measured, above)
# Its tail against the back wall (0.5 mm off): its axle 54 mm behind the cell's centre. There its makers calibrate its
# fronts ("front sensor calibration is with the mouse against the rear wall": parameters.h)
TAIL_BACK_MM = 180.0 / 2 - 12.0 / 2 - 0.5 + BOARD_Y_MM[0]
# Its start: its hand start moves 40 mm "to the cell centre" (mouse.cpp), so it is put down with its axle 40 mm behind
# the cell's centre, its tail 14 mm off the back wall (against it, it would turn on the spot 14 mm short of each cell's
# middle until a wall ahead puts it right, and its front corners, 77 mm out from its axle, would reach the walls)
START_BACK_MM = 40.0

# ---- Its sensors (hardware.h): an emitter pin and an analog input each ------------------------------------------------
# name: (its input pin (A0..A3: 18..21), its emitter's pin, (x, y) mm, axis deg from +x). Measured from its photo
# (photo.py, at 10 +- 1.5 mm up: their sleeves' axes): its fronts at its front corners, in sleeves 10 mm across, their
# open ends at (+-45.9 +- 1.5, 56.2 +- 1.8), toed out: a cylinder 10 mm across fits its right one's silhouette as well
# from 64 to 80 deg (worse past 82); its firmware's front walls (each front over 20, its calibration 100) rule out
# under 78 deg: there they read a corridor's side walls ahead as a wall (ratasim/ir.py's beams). So 80 deg, toed out
# 10. Its diagonals inside them, nearer its middle and
# further ahead, their emitters' domes at (+-31.8 +- 1.1, 69.9 +- 2.3), looking out at 38 +- 8 deg. Its left ones as
# its right ones (the left front's sleeve, half hidden, at (-43.5 +- 1.9, 56.7 +- 1.9)). Its diagonals there see the
# front wall of the cell they are centred in, as its firmware's note says (parameters.h).
IR_SENSORS = {
    'LF': (18, 7, (-45.9, 56.2), 100.0),
    'RF': (19, 4, (45.9, 56.2), 80.0),
    'LD': (20, 5, (-31.8, 69.9), 142.0),
    'RD': (21, 6, (31.8, 69.9), 38.0),
}
IR_Z_MM = 10.0
IR_HALF_DEG = 10.0                  # assumed: its spot's half-intensity half angle
# What each reads (10-bit counts, lit less dark): light A / d^2 and its incidence's cosine (ratasim/ir.py). Its
# makers' calibrations (parameters.h) give A: its diagonals read LD_CAL, RD_CAL (150) with the robot centred in a cell
# between walls (its note: there they see the front wall too, which a calibration leaves out); its fronts LF_CAL 190,
# RF_CAL 165 with its tail against the cell's back wall (TAIL_BACK_MM).
CAL = {'LD': 150, 'RD': 150, 'LF': 190, 'RF': 165}
IR_DARK = 20                        # assumed
IR_NOISE = 2.0                      # assumed: counts rms

# ---- Its pins (hardware.h) -------------------------------------------------------------------------------------------
BUTTON, SEL1, RED_LED, GREEN_LED = 2, 3, 13, 17

# ---- Its start (ui.cpp: doButton, waitForStart) -----------------------------------------------------------------------
# Its selector's SEL1 high: mouseRunMaze (its search to its goal and back, its run with turns on the spot, its run with
# smooth turns, a hand in front of its right front sensor before each); low: its search there and back only.


def start(run=True):
    """Switched on in the start cell, its axle 40 mm behind its middle; its selector set; its button pressed (it
    blinks, waiting); a hand in front of its right front sensor, then away: it goes."""
    return [('say', 'switched on in the start cell, 40 mm behind its middle'), ('wait', 1000),
            ('switches', 1 if run else 0),
            ('say', f'selector: {"run the maze (search, then its two runs)" if run else "search only"}; its button'),
            ('press', 'button', 200), ('wait', 1000),
            ('say', 'a hand in front of its right front sensor, then away: it goes'), ('hand', ['RF'], 400),
            ('wait', 600)]


def hand_start():
    """Before each of its runs: a hand in front of its right front sensor, then away."""
    return [('say', 'a hand in front of its right front sensor, then away: its next run'), ('hand', ['RF'], 400),
            ('wait', 600)]
