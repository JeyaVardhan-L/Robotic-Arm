"""Joint torque controllers.

All of these need to command torque. A hobby servo only accepts a position, so
none of them can run on the arm as built; they show what torque-controlled
actuators would change. `gravity_offset` is the exception: it only shifts the
position command.
"""

from dataclasses import dataclass, field

import numpy as np

from armkit.dynamics import gravity_torque, inverse, mass_matrix
from armkit.model import Arm, Array


@dataclass(frozen=True)
class Gains:
    kp: Array
    ki: Array
    kd: Array


def gains_for(inertia: Array, natural_frequency: float = 25.0, integral: float = 5.0) -> Gains:
    """Critically damped gains for joints with the given inertia, ignoring coupling."""
    return Gains(
        kp=inertia * natural_frequency**2,
        ki=inertia * natural_frequency**2 * integral,
        kd=2 * natural_frequency * inertia,
    )


@dataclass
class Pid:
    gains: Gains
    limit: Array  # torque limit, N m
    integral: Array = field(default_factory=lambda: np.zeros(5))

    def torque(
        self, q: Array, qd: Array, wanted_q: Array, wanted_qd: Array, dt: float,
        feedforward: Array | None = None,
    ) -> Array:  # fmt: skip
        error = wanted_q - q
        g = self.gains
        output = g.kp * error + g.kd * (wanted_qd - qd) + self.integral
        if feedforward is not None:
            output = output + feedforward
        saturated = np.abs(output) >= self.limit
        # Stop integrating while saturated (anti-windup).
        self.integral = self.integral + np.where(saturated, 0.0, g.ki * error * dt)
        return np.asarray(np.clip(output, -self.limit, self.limit))


def computed_torque(
    arm: Arm, q: Array, qd: Array, wanted_q: Array, wanted_qd: Array, wanted_qdd: Array,
    armature: Array, natural_frequency: float = 25.0,
) -> Array:  # fmt: skip
    """Cancel the model's dynamics, leaving a linear error equation per joint."""
    acceleration = (
        wanted_qdd
        + natural_frequency**2 * (wanted_q - q)
        + 2 * natural_frequency * (wanted_qd - qd)
    )
    matrix = mass_matrix(arm, q) + np.diag(armature)
    bias = inverse(arm, q, qd, np.zeros(5))
    return np.asarray(matrix @ acceleration + bias)


def gravity_offset(arm: Arm, wanted_q: Array, stiffness: Array) -> Array:
    """Command for a position servo, shifted to cancel its droop under gravity."""
    return np.asarray(wanted_q + gravity_torque(arm, wanted_q) / stiffness)
