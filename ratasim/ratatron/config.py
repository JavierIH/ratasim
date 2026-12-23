"""Ratatron's constants, read from its firmware's robot_config.h (one source of truth) and its CAD geometry."""
import os
import re

from .. import paths
from ..config import CAP_MM, CELL_MM, SLOT_D_MM, SLOT_W_MM, WALL_H_MM, WALL_MM   # noqa: F401 (the maze's)

RATATRON_DIR = os.environ.get('RATATRON_DIR', paths.RATATRON)     # its repository, or a fork of it
FIRMWARE_SRC = os.path.join(RATATRON_DIR, 'firmware', 'src')
SIM_DIR = os.path.dirname(os.path.abspath(__file__))    # its package: its fw/, its assets/
ASSETS = os.path.join(SIM_DIR, 'assets')


def firmware_constants(path=os.path.join(FIRMWARE_SRC, 'robot_config.h')):
    values = {}
    with open(path) as f:
        for line in f:
            m = re.match(r'#define\s+(\w+)\s+\(?(-?[\d.]+)f?\)?', line)
            if m:
                values[m.group(1)] = float(m.group(2))
    return values


FW = firmware_constants()

assert FW['CELL_MM'] == CELL_MM     # its firmware's cell, the maze's

# ---- Robot (mm, FreeCAD assembly frame: x right, y forward, z up, origin between the axles at their height) ----
TIRE_RADIUS_MM = 14.3               # tires x 23..36, z -9.3..19.3 (CAD)
AXLE_Z_MM = 5.0                     # wheel centres' height in the CAD frame
GROUND_Z_MM = AXLE_Z_MM - TIRE_RADIUS_MM    # -9.3: the floor in the CAD frame
TIRE_WIDTH_MM = 13.0
WHEEL_X_MM = 29.5                   # tires' centre line (CAD)
# Contact track: a real 90 deg in-place turn takes TICKS_PER_TURN of wheel difference (the tires scrub, the contact
# is nearer the inside edge): the simulated wheels touch the floor this far from the centre, the same 403 ticks.
CONTACT_X_MM = FW['TICKS_PER_TURN'] / FW['WHEEL_TICKS_PER_MM'] / (3.14159265 / 2)
MASS_KG = 0.100                     # assumed (not measured): micromouse of this size with a 2S LiPo
# Centre of mass, estimated from the CAD by parts (2S LiPo ~25 g behind the axle at y -22; motors, wheels and PCB on
# it; the printed body and the sensors ahead): on the axle. 6 mm ahead made every fast curve slide wide.
COM_MM = (0.0, 0.5, 8.0)
# Skids (CAD): spherical caps R 13 mm, 10 mm across, lowest point at z -9.0 (0.3 mm above the nominal floor; the
# real gap, tires loaded, still to be measured), on the centre line at y +26 (front) and -23 (back).
SKID_Y_MM = (26.0, -23.0)
SKID_R_MM = 13.0
SKID_Z_MM = -9.0
# Sensors (Sharp GP2Y0A51SK0F, 27 mm tall bodies in the CAD): the centre of each front face, its direction (deg
# from +x, counter-clockwise): FL/FR outside, facing forward; SL/SR at the nose, angled 15 deg forward.
IR_SENSORS = {          # name: (firmware index, ADC channel, (x, y, z) mm, direction deg)
    'FL': (0, 9, (-27.5, 29.1, 9.0), 90.0),
    'FR': (1, 6, (27.5, 29.1, 9.0), 90.0),
    'SL': (2, 8, (-15.19, 37.32, 9.0), 165.0),
    'SR': (3, 7, (15.19, 37.32, 9.0), 15.0),
}


# ---- Its start (docs/usage.md of its repository; ratasim/start.py) -----------------------------------------------
RACES = {1: 'left wall follower', 2: 'right wall follower', 3: 'no curves', 4: 'FAST 800 CURVE 300',
         5: 'FAST 900 CURVE 400', 6: 'FAST 900 CURVE 480'}


def start(race=None):
    """As at a competition: switched on in the start cell facing north, SELECT picks mode 1 (the search: to the goal
    and back, mapping) and START launches it after a 5 s countdown. race k instead, on the map it saved: SELECT
    twice (mode 2), START opens the race menu (race 1), SELECT k-1 times, START."""
    steps = [('say', 'switched on in the start cell'), ('wait', 1000)]
    if race is None:
        return steps + [('say', 'SELECT: mode 1, the search'), ('press', 'select'), ('wait', 500),
                        ('say', 'START: the search, after a 5 s countdown'), ('press', 'start'), ('wait', 500)]
    if race not in RACES:
        raise ValueError(f'no race {race} (1-{len(RACES)})')
    steps += [('say', 'SELECT twice: mode 2, the races'), ('press', 'select'), ('wait', 300), ('press', 'select'),
              ('wait', 300), ('say', 'START: the race menu'), ('press', 'start'), ('wait', 300)]
    if race > 1:
        steps.append(('say', f'SELECT {race - 1} times: race {race}'))
    for _ in range(race - 1):
        steps += [('press', 'select'), ('wait', 300)]
    return steps + [('say', f'START: race 2.{race} ({RACES[race]}), after a 5 s countdown'), ('press', 'start'),
                    ('wait', 500)]
