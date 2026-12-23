"""A model of a hobby servo: what happens between a position command and torque.

A hobby servo takes only a position. Inside, a small controller drives a motor
through gears until a potentiometer on the output matches the command. The model
here has:

- a speed limit: the set point moves towards the command no faster than the
  no-load speed
- a deadband: commands closer than this to the set point are ignored
- finite stiffness: torque grows with the position error, so load causes droop
- backlash: play in the gears, inside which no torque is passed
- a torque-speed line: available torque falls to zero at the no-load speed, and
  stays at stall torque when the load drives the motor backwards
- pulse quantisation: commands arrive once per PWM frame

The datasheet gives stall torque and speed. The rest are assumptions, set in
arm.yaml, that have not been measured.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from robot.spec import ARM_JOINTS, Spec
from sim.base import Array

#: Hobby servos are refreshed by one pulse every 20 ms.
FRAME_S = 0.02


@dataclass(frozen=True)
class ServoParams:
    stall_torque: Array
    no_load_speed: Array
    stiffness: Array  # N m per rad
    damping: Array  # N m s per rad
    deadband: Array  # rad
    backlash: Array  # rad, total play
    armature: Array  # reflected rotor inertia, kg m^2

    def ideal(self) -> "ServoParams":
        """The same servo without deadband or backlash."""
        zero = np.zeros_like(self.deadband)
        return replace(self, deadband=zero, backlash=zero)


def servo_params(spec: Spec) -> ServoParams:
    def per_joint(key: str) -> Array:
        return np.array([spec[f"servos.{spec.servo(j)}.{key}"] for j in ARM_JOINTS])

    stall = per_joint("stall_torque")
    stiffness = stall / per_joint("full_torque_error")
    armature = per_joint("armature")
    return ServoParams(
        stall_torque=stall,
        no_load_speed=(math.pi / 3) / per_joint("time_per_60deg"),
        stiffness=stiffness,
        damping=per_joint("damping_ratio") * 2 * np.sqrt(stiffness * armature),
        deadband=per_joint("deadband"),
        backlash=per_joint("backlash"),
        armature=armature,
    )


class ServoBank:
    """Five servos. Call `command` whenever you like and `torque` every physics step."""

    def __init__(self, params: ServoParams, q0: Array, frame: float = FRAME_S) -> None:
        self.params = params
        self.frame = frame
        self.target = np.array(q0, dtype=np.float64)  # latest command
        self.latched = self.target.copy()  # command seen by the servo this frame
        self.setpoint = self.target.copy()  # where the gear train is being driven
        self._since_frame = 0.0

    def command(self, q: Array) -> None:
        self.target = np.array(q, dtype=np.float64)

    def torque(self, q: Array, qd: Array, dt: float) -> Array:
        p = self.params
        self._since_frame += dt
        if self._since_frame >= self.frame - 1e-9:
            self._since_frame = 0.0
            self.latched = self.target.copy()

        before = self.setpoint.copy()
        gap = self.latched - self.setpoint
        move = np.where(np.abs(gap) > p.deadband, gap, 0.0)
        self.setpoint += np.clip(move, -p.no_load_speed * dt, p.no_load_speed * dt)
        # A stalled motor does not wind up beyond the error that gives stall torque.
        reach = p.stall_torque / p.stiffness + p.backlash / 2
        self.setpoint = np.clip(self.setpoint, q - reach, q + reach)

        # Damping acts on the difference from the commanded motion, so that it does
        # not slow a servo that is simply keeping up.
        setpoint_speed = np.clip((self.setpoint - before) / dt, -p.no_load_speed, p.no_load_speed)
        error = self.setpoint - q
        engaged = np.sign(error) * np.maximum(np.abs(error) - p.backlash / 2, 0.0)
        wanted = p.stiffness * engaged - p.damping * (qd - setpoint_speed)
        fraction = np.clip(qd / p.no_load_speed, -1.0, 1.0)
        highest = p.stall_torque * np.minimum(1.0 - fraction, 1.0)
        lowest = -p.stall_torque * np.minimum(1.0 + fraction, 1.0)
        return np.asarray(np.clip(wanted, lowest, highest))
