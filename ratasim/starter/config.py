"""The starter robot in numbers: change them and it is another robot, its body, its drawing (model.py) and its motors
made from them. As they are, NezumiBot's (OPRobots; ratasim/nezumibot/config.py says where each comes from): a chassis
on two N20 motors and two foam pads. Its frame: x right, y forward, z up, mm, its origin between its wheels on the axle.

To try one on a run: ratasim starter --set WHEEL_RADIUS_MM=12. For a robot of your own with yours: ratasim new.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, 'build')
EXAMPLE = os.path.join(HERE, 'fw', 'example')           # what it runs with no --fw: 'solver' solves the maze
FW_DIR = os.environ.get('STARTER_FW_DIR', EXAMPLE)      # its firmware's files (--fw)

# ---- Measure these on your robot ---------------------------------------------------------------------------------
WHEEL_RADIUS_MM = 15.0          # its tyre's
WHEEL_WIDTH_MM = 11.0
TRACK_MM = 70.44                # between its tyres' centre lines
FRONT_MM, BACK_MM = 45.0, 29.0  # its chassis's (what touches a wall): from the axle to its front and its back ...
WIDTH_MM = 72.0                 # ... its width ...
CLEARANCE_MM, TOP_MM = 3.0, 38.15       # ... its underside and its top over the floor
SKIDS_MM = {'front': (18.0, 31.0, 42.0), 'rear': (30.0, -27.5, -18.5)}  # what else it stands on, from its underside to
                                # the floor: its width, from and to where along y
SKID_GAP_MM = 0.2               # its pads this far over the floor with it level, so that it stands on its wheels and leans on
                                # the pad its weight falls to. With both on the floor they carry its tyres' load
MASS_KG = 0.128                 # with its battery and its wheels
WHEEL_MASS_KG = 0.004           # each
COM_MM = (0.33, 2.06, 4.52)     # its centre of mass (balance it on an edge)
INERTIA_KG_M2 = (6e-5, 5e-5, 8e-5)      # its chassis's about it, around x, y and z (z: how hard it is to turn)
GEAR = 42.95                    # motor turns for one of its wheel
ENCODER_TICKS = 28              # for one of its motor
BATTERY_V = 7.4                 # a 2S LiPo
FAN_DOWNFORCE_N = 0.0           # its fan's at full duty (hal_fan), as its duty squared: none. A scale under it says
# Its distance sensors, in hal.h's order (HAL_FL ...; one more there is one more here): where each is, and where it
# looks (deg from +x, counter-clockwise: 90 is forward).
IR_SENSORS = {
    'FL': ((-27.5, 29.1, 4.0), 90.0),
    'SL': ((-15.19, 37.32, 4.0), 165.0),
    'SR': ((15.19, 37.32, 4.0), 15.0),
    'FR': ((27.5, 29.1, 4.0), 90.0),
}

# ---- Its motors: from their datasheet, or fitted to a test of the real robot (ratasim bench, ratasim fit) ----------
MOTOR_KE = 6.0 / (30000 * 2 * math.pi / 60)     # V s/rad: 30000 rpm free at 6 V (with no gears)
MOTOR_R_OHM = 10.0              # its winding's and its driver's
MOTOR_FRICTION_NM = 1.2e-4      # at the motor's shaft
MOTOR_ROTOR_INERTIA = 1e-9      # kg m^2
GEAR_EFFICIENCY = 0.7
TIRE_FRICTION = 0.8
TYRE_CREEP = (0.002, 1.0)       # how stiffly its tyres hold (MuJoCo's solreffriction)

# ---- Its sensors' readings -----------------------------------------------------------------------------------------
IR_FAR_MM = 300                 # nothing in the beam (HAL_IR_FAR_MM)
IR_NOISE_MM = 0.8               # each reading's (one sigma)
IR_SPREAD_DEG = 2.5             # three rays: the beam's spot
GYRO_NOISE_DPS = 0.3
DUTY_MAX = 1000                 # HAL_DUTY_MAX

MICROMETERS_PER_TICK = 2 * math.pi * WHEEL_RADIUS_MM * 1000 / (GEAR * ENCODER_TICKS)       # 78.37


def start():
    """Put down in the start cell, its button pressed: its example waits for it, then 1 s."""
    return [('put_down', (0, 0), 0.0), ('wait', 300), ('say', 'its button pressed'), ('press', 'button', 100),
            ('wait', 1200)]
