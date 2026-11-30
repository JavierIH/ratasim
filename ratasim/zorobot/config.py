"""ZoroBot3 (OPRobots, github.com/OPRobots/ZoroBot3) in the simulator: where its repository is, its geometry and
the physics assumed for it. Robot frame (mm): x right, y forward, z up, origin on the axle between the wheels."""
import math
import os

from .. import config as RC
from .. import paths

# The ZoroBot3 repository: the submodule external/ZoroBot3 (its sources are not copied here).
ZORO_DIR = os.environ.get('ZOROBOT3_DIR', paths.ZOROBOT3)
ZORO_SRC = os.path.join(ZORO_DIR, 'source_code')
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, 'build')             # generated meshes, the firmware library, flash images

# ---- From its firmware (include/config.h, constants.h) -------------------------------------------------------
MICROMETERS_PER_TICK = 10.494055
ROBOT_FRONT_LENGTH = 48.121
ROBOT_BACK_LENGTH = 40.706
ROBOT_WIDTH = 70.2
WHEELS_SEPARATION = 62.0
CELL_MM = RC.CELL_MM
# Its start: its tail against the start cell's back wall, as its firmware counts it (MOVE_START,
# set_starting_position: its axle ROBOT_BACK_LENGTH + WALL_WIDTH / 2 from the wall's middle). Put in the cell's middle
# (as up to 2026-11-30) it was 43 mm further on than its firmware counted until a wall's end or a front wall put it
# right, and its side sensors' calibration at its exploration's start (floodfill.c, side_sensors_calibration) read the
# next cell's walls: its searches in Portugal 2025's final, the stairs and br2025 did not reach the goal.
START_AXLE_MM = ROBOT_BACK_LENGTH + 12.0 / 2 + 0.3
START_BACK_MM = CELL_MM / 2 - START_AXLE_MM

# ---- From its Onshape assembly (cad.py): the "Full Assembly" exported as one STEP file into cad/ (not committed)
CAD_STEP = os.environ.get('ZOROBOT3_STEP', os.path.join(HERE, 'cad', 'Full_Assembly.step'))
CAD_MESHES = os.path.join(BUILD, 'cad')
# IR sensors: the emitters' centres (x, y mm) and axes (deg from +x counter-clockwise, 90 = forward). The wall
# sensors are crossed: the one for the right wall stands on the left.
IR_SENSORS = {          # firmware index: (x, y), direction
    'FL': (0, (-28.99, 20.77), 96.1),
    'FR': (1, (28.64, 20.78), 82.1),
    'SL': (2, (13.88, 42.67), 141.0),
    'SR': (3, (-14.10, 42.93), 37.1),
}
# Its side sensors where its CAD has them. Its firmware takes a side wall as lost when the side distance passes 115 mm
# (SENSOR_SIDE_DETECTION) and then counts its axle 116 mm (right) and 110 (left) before the end of the cell
# (run_straight, LEFT/RIGHT_WALL_LOSS_TO_SENSING_POINT_DISTANCE, measured on the robot by its makers). As the CAD has
# them they lose a wall's end, standing still, with the axle 111 (right) and 115.5 mm (left) before it (+-2 deg give
# the makers' numbers exactly; their beam's width does not move it, 3 mm a degree does), and the searches reach the
# goal in every maze tried (ratasim matrix, 7 mazes); +-2 deg broke one (OSHWDEM 2026's).
SIDE_FORWARD_DEG = {'SL': float(os.environ.get('ZOROBOT_SL_FORWARD_DEG', '0')),
                    'SR': float(os.environ.get('ZOROBOT_SR_FORWARD_DEG', '0'))}
for _n, _s in (('SL', -1), ('SR', 1)):
    IR_SENSORS[_n] = IR_SENSORS[_n][:2] + (IR_SENSORS[_n][2] + _s * SIDE_FORWARD_DEG[_n],)
# Its side sensors seeing from where it will be this much later (s). Its firmware since 2026 lets go of a wall 6-8 ms
# after its reading crosses (WALL_DETECT_RELEASE_COUNT, an EMA, a median of three: c83c6e6, 18e21af): about 9 mm a m/s
# in the simulator, which at its runs' 2 m/s put the losses at 90 and 97 mm and began its turns late (its 90 deg
# turns to the right ended 23-34 mm outside; ratasim turns). With the same firmware the real robot's turns end centred
# with 110/116: it does not lose those mm at speed, or sees the ends earlier, as KOGUMA's maker measured on his (6 mm
# a m/s, its cause unknown to him: ratasim/koguma/config.py, MEASURED_SIDE_LEAD_S). 8 ms, its firmware's delay: its
# turns' exits 16 to 8.9 mm rms (219 turns, 7 mazes, speeds 1-3) and its speed runs on known mazes at the goal in 25
# of 63 (7 mazes, speeds 1-3, seeds 1-3; 12 before); 6 ms (KOGUMA's) a little fewer.
SIDE_LEAD_S = float(os.environ.get('ZOROBOT_SIDE_LEAD_S', '0.008'))
IR_Z_MM = 2.66              # the emitters' height over the axle (11.75 over the board)
BOARD_FRONT_MM = 51.23      # the board's outline from the axle: a semicircle in front
TIRE_CAD_RADIUS_MM = 11.56  # less than the firmware's 12.44 (below): the visual tire is scaled to it

# ---- Drive (README: 8520 coreless motors, pinion 8T, wheel gear 40T, encoder gear 22T, AS5145B) ---------------
GEAR = 40 / 8
ENCODER_COUNTS_PER_WHEEL_REV = 4096 * 40 / 22
WHEEL_RADIUS_MM = ENCODER_COUNTS_PER_WHEEL_REV * MICROMETERS_PER_TICK / 1000 / (2 * math.pi)   # 12.44
AXLE_HEIGHT_MM = WHEEL_RADIUS_MM
PCB_THICK_MM = 0.80
AXLE_OVER_PCB_MM = 9.09      # the axle over the board's top face

# ---- Physics: its mass, suction and motors' resistance from its makers (OPRobots, 2026-11); the rest assumed -----
MASS_KG = 0.075             # 2S 260 mAh LiPo, two 8520, a PCB chassis, printed brackets and fan
# Its yaw inertia (kg m^2): KOGUMA's, fitted to its logs, is 3.7e-5 at 78 g (a 22 mm radius of gyration); its own
# battery, motors and fan sit closer to its middle: 2.9e-5 (19.7 mm). A uniform board's 8.8e-5 made its firmware's PI
# (no feed-forward) overshoot every turn by 2-4 deg; at 4e-5 its speed runs' turns end 3-5 mm wide of the path its
# firmware commands, and its 1.3 m of 45 deg turns along rows 0-1 (no wall to resync on) end on the posts (9,1) and (15,2).
YAW_INERTIA = float(os.environ.get('ZOROBOT_YAW_INERTIA', '2.9e-5'))
COM_MM = (0.0, 4.0, 2.0)
BATTERY_V = 8.0
# 8520 coreless at 7.4 V, from its makers (the specification's): 50000 rpm free, 0.2 A free, 5 A stall (1.5 ohm;
# its specification's "about 2 ohm" would stall at 3.7 A)
MOTOR_R_OHM = 7.4 / 5.0
MOTOR_KE = 7.4 / (50000 * 2 * math.pi / 60)    # V s/rad = N m/A
MOTOR_ROTOR_INERTIA = 6e-9                     # kg m^2 (on the motor shaft)
GEAR_EFFICIENCY = 0.85
MOTOR_FRICTION_NM = MOTOR_KE * 0.2             # at the motor shaft: its free current's torque
TIRE_FRICTION = 1.1
# Its tyres' grip on the floor: single contact points (ellipsoids), their friction stiff (MuJoCo's solreffriction:
# its time constant, its damping ratio). With the default soft friction its tyres crept sideways at 0.23 m/s in its
# speed runs' turns (6 deg of slip at 60 % of their grip), every turn ending 20-40 mm wide of its cell's centre.
TYRE_CREEP = (0.002, 1.0)
# Its tyres sliding sideways in its turns (ratasim/tyre.py): their cornering stiffness, per radian of slip angle.
TYRE_CORNERING = float(os.environ.get('RATASIM_TYRE_C', '0')) or None
FAN_DOWNFORCE_N = 7.5                           # at 100 % duty, quadratic in it: its makers' 350-400 g at 70 %


# ---- Its start (ratasim/start.py) ---------------------------------------------------------------------------------
def start(run=False, known=False):
    """Boots, its menu's run picked with its buttons (MODE, UP), a hand in front of its right front sensor: EXPLORE;
    another in front of its left one right after: EXPLORE & RUN. known: its maze already in its EEPROM, a hand in front
    of its left front sensor: its speed run on it (main.c: floodfill_start_run)."""
    steps = [('say', 'booting'), ('wait', 3500), ('press', 'mode'), ('wait', 400), ('press', 'up'), ('wait', 800)]
    if known:
        return steps + [('say', 'a hand in front of the left front sensor: RUN on its maze'), ('hand', ['FL'], 500),
                        ('wait', 2500)]
    steps += [('say', 'a hand in front of the right front sensor: EXPLORE' + (' & RUN' if run else '')),
              ('hand', ['FR'], 500), ('wait', 900)]
    if run:
        steps.append(('hand', ['FL'], 500))   # SENSOR_START_MIN_MS 350 since 2026
    return steps + [('wait', 2500)]
