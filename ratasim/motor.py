"""A brushed DC motor through its gears, as most robots here have them (their config.py's values).

At its shaft: torque = ke (V - ke w) / R, V its duty (-1..1) times the voltage across it, w its shaft's speed; less a
constant friction once it turns (|w| > 1 rad/s), against the way it turns. At the wheel: that times the gear ratio and
the gears' efficiency. Coasting (its driver off): only the friction, at the wheel.

    motor = DCMotor(ke=C.MOTOR_KE, r_ohm=C.MOTOR_R_OHM, gear=C.GEAR, efficiency=C.GEAR_EFFICIENCY,
                    friction_nm=C.MOTOR_FRICTION_NM)
    data.ctrl[act] = motor.torque(duty, battery_v, data.qvel[wheel_dof])    # N m at the wheel's joint

ke is both its back-EMF constant (V s/rad) and its torque constant (N m/A): one number in SI units. A motor on its
wheel's axle (no gears: KERISE, Fujin) has gear 1, efficiency 1.
"""
import math


class DCMotor:
    def __init__(self, ke, r_ohm, gear=1.0, efficiency=1.0, friction_nm=0.0):
        self.ke, self.r_ohm, self.gear, self.efficiency, self.friction_nm = ke, r_ohm, gear, efficiency, friction_nm

    def torque(self, duty, volts, w_wheel):
        """Its torque at the wheel (N m) driven at duty (-1..1, clipped) of volts, its wheel at w_wheel (rad/s)."""
        w = w_wheel * self.gear                      # its shaft's rad/s
        v = max(-1.0, min(1.0, duty)) * volts
        t = self.ke * (v - self.ke * w) / self.r_ohm
        if self.friction_nm and abs(w) > 1:
            t -= math.copysign(self.friction_nm, w)
        return t * self.gear * self.efficiency

    def coast(self, w_wheel, efficiency=False):
        """Its torque at the wheel with its driver off: its friction only (through its gears' efficiency, if
        efficiency)."""
        w = w_wheel * self.gear
        if abs(w) <= 1:
            return 0.0
        t = -math.copysign(self.friction_nm, w) * self.gear
        return t * self.efficiency if efficiency else t
