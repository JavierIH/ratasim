"""NezumiBot (OPRobots, github.com/OPRobots/NezumiBot) in the simulator: where its repository is, its geometry and
the physics assumed for it. Its frame (its 3D model, assets/): x right, y forward, z up, mm, origin between the wheels
at the axle's height."""
import json
import math
import os

from .. import paths

NEZUMI_DIR = os.environ.get('NEZUMIBOT_DIR', os.path.join(paths.EXTERNAL, 'NezumiBot'))
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, 'build')             # its firmware library

# ---- From its firmware (include/config.h, sensors.h, motors.c) -------------------------------------------------
MICROMETERS_PER_TICK = 78.3699
PWM_MAX = 1024                                  # MOTORES_MAX_PWM
# Its Sharp GP2Y0A51SK0F where Ratatron has them (its chassis), in its DMA order (sensors_raw): front left (PA3),
# left (PA2), right (PA1), front right (PA0); Ratatron's names for them.
SENSORS = ('FL', 'SL', 'SR', 'FR')

# ---- From its 3D model (assets/, nezumi_params.json) ------------------------------------------------------------
ASSETS = os.path.join(HERE, 'assets')
PARAMS = json.load(open(os.path.join(ASSETS, 'nezumi_params.json')))
# Its Rueda.stl rims on the N20 gearboxes, Ø30 tyres (measured) 11 mm wide, 70.4 mm apart.
WHEEL_RADIUS_MM = PARAMS['tire_radius_mm']
WHEEL_WIDTH_MM = PARAMS['tire_width_mm']
CONTACT_X_MM = PARAMS['tire_center_x_mm']
AXLE_Z_MM = PARAMS['axle_z_mm']
GROUND_Z_MM = PARAMS['ground_z_mm']             # -15
HULL_BOX_MM = PARAMS['hull_box_mm']             # base, lid and rear cover
SKIDS = PARAMS['skids']                         # two 3 mm foam pads down to the floor, front and back ...
SKID_GAP_MM = 0.2                               # ... which give under its weight: it stands on its wheels and leans on
                                                # one. Rigid and both on the floor, they carried 3/4 of it as it went
# Its Sharp GP2Y0A51SK0F where Ratatron has them (its base is Ratatron's chassis): the centre of each front face and
# its direction (deg from +x, counter-clockwise), 4 mm over the axle.
IR_SENSORS = {n: (tuple(v['pos_mm']), v['dir_deg']) for n, v in PARAMS['ir_sensors'].items()}
# What they read: nobody measured NezumiBot's, so Ratatron's, measured on it (at its 64aaa1e): each one's distance for its
# counts, mm = ((a x + b) x + c) x + d (its infrared.c, fitted on 2024-10-16), and what each reads with the robot in the
# middle of a cell (its robot_config.h), from which how much longer than its beam it reads.
SHARP_CUBIC = {'FL': (-0.00000002278, 0.000132, -0.2627, 237.7), 'FR': (-0.00000003535, 0.0001995, -0.3834, 317.6),
               'SL': (-0.00000005219, 0.0002629, -0.4566, 325.6), 'SR': (-0.00000003241, 0.0001505, -0.25, 189.0)}
SHARP_MAX_MM = 400.0
SHARP_CENTRED_MM = {'FL': 94 - 15 / 2, 'FR': 94 + 15 / 2, 'SL': 89.0, 'SR': 76.0}
LANE_MM = 168.0                                 # between a corridor's walls
IR_PERIOD_MS = 16                               # each sensor measures every 16 ms and holds its output
IR_NOISE_MM = 0.8
IR_FAR_MM = 300.0                               # nothing in the beam: the farthest reading
IR_SPREAD_DEG = 2.5                             # three rays: the beam's spot
MASS_KG = PARAMS['mass_kg_estimate']            # estimated by parts (2S LiPo ~20 g, N20 ~10.5 g each, PLA by volume)
COM_MM = tuple(PARAMS['com_mm_estimate'])

# ---- Assumed (nothing measured) ----------------------------------------------------------------------------------
BATTERY_V = 7.4                                 # a 2S LiPo
# N20 6 V with a 7-pulse magnetic encoder: its 78.37 um a tick on Ø30 tyres, 1203 ticks a turn (43:1)
GEAR = 2 * math.pi * WHEEL_RADIUS_MM * 1000 / MICROMETERS_PER_TICK / 28
MOTOR_KE = 6.0 / (30000 * 2 * math.pi / 60)    # V s/rad: 30000 rpm free at 6 V
MOTOR_R_OHM = 10.0
MOTOR_FRICTION_NM = 1.2e-4                      # at the motor shaft
MOTOR_ROTOR_INERTIA = 1e-9                      # kg m^2
GEAR_EFFICIENCY = 0.7
TIRE_FRICTION = 0.8
# Its tyres' grip, their friction stiff (MuJoCo's solreffriction: its time constant, its damping ratio), as ZoroBot3's.
# With the default soft friction its tyres crept under the drag of its foam pads (0.03 N): its wheels turned 7 % more
# than it went at 0.5 m/s (ratasim bench nezumibot step), 3 % on its way through a maze.
TYRE_CREEP = (0.002, 1.0)


# ---- Its start (main.c at 64a2f35, 2025-10-04; ratasim/start.py) ---------------------------------------------------
def start(hand='left', party=False):
    """Held in the air, a hand at a side sensor picks the party (left: it swaps walls every 3 s after 15 s; right: no
    party), another the wall it follows; put down in the start cell with its start/stop module (since 2024) waiting,
    its remote's START: it starts 2 s later. (A hand in front of its front left sensor starts it too, as in 2023; with
    its module waiting it would not move: its wall follower stops its motors while the module's line is low.)"""
    side = {'left': 'SL', 'right': 'SR'}
    return [('lift',), ('say', 'held in the air: booting'), ('wait', 1000),
            ('say', 'a hand at its ' + ('left sensor: party' if party else 'right sensor: no party')),
            ('hand', [side['left' if party else 'right']], 250), ('wait', 1200),
            ('say', f'a hand at its {hand} sensor: it follows the {hand} wall'),
            ('hand', [side[hand]], 250), ('wait', 1200),
            ('say', 'put down in the start cell; its start module\'s remote: START'), ('put_down', (0, 0), 0.0),
            ('wait', 500), ('module', 'start'), ('wait', 2500)]
