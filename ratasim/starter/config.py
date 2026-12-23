"""The starter robot: a firmware written against ratasim's minimal HAL (fw/hal.h) in a ready-made body, NezumiBot's
(ratasim/nezumibot: its model, motors and encoders), with ideal distance sensors where its Sharp IR are."""
import os

from ..nezumibot import config as N

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, 'build')
EXAMPLE = os.path.join(HERE, 'fw', 'example')
FW_DIR = os.environ.get('STARTER_FW_DIR', EXAMPLE)      # its firmware's files (--fw)

SENSORS = ('FL', 'SL', 'SR', 'FR')              # hal.h's order
IR_FAR_MM = 300                                 # HAL_IR_FAR_MM
IR_NOISE_MM = 0.8                               # each reading's (Ratatron's Sharp sensors')
IR_SPREAD_DEG = 2.5                             # three rays: the beam's spot
GYRO_NOISE_DPS = 0.3
DUTY_MAX = 1000                                 # HAL_DUTY_MAX


def start():
    """Put down in the start cell, its button pressed: its example waits for it, then 1 s."""
    return [('put_down', (0, 0), 0.0), ('wait', 300), ('say', 'its button pressed'), ('press', 'button', 100),
            ('wait', 1200)]


__all__ = ['N']
