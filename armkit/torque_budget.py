"""How much of each servo's stall torque holding still and moving require.

Stall torque is the most a servo gives at zero speed, briefly. A common rule of
thumb is to keep the continuous load well below it; `SAFE_FRACTION` is the
assumption used here.
"""

from dataclasses import dataclass

import numpy as np

from armkit.dynamics import gravity_torque, inverse
from armkit.model import Arm, Array

SAFE_FRACTION = 0.3


@dataclass(frozen=True)
class JointBudget:
    joint: str
    stall_torque: float
    worst_static_torque: float  # holding still, over all sampled poses
    worst_dynamic_torque: float  # with random velocities and accelerations
    worst_static_pose: Array

    @property
    def static_fraction(self) -> float:
        return self.worst_static_torque / self.stall_torque


def torque_budget(
    arm: Arm,
    payload: float = 0.0,
    samples: int = 4000,
    acceleration: float = 5.0,
    seed: int = 0,
) -> list[JointBudget]:
    """Largest torque per joint over random poses inside the limits.

    The fully stretched pose is included because gravity load peaks there.
    """
    loaded = arm.with_payload(payload) if payload > 0 else arm
    rng = np.random.default_rng(seed)
    stretched = np.clip(np.zeros(len(arm.names)), arm.lower, arm.upper)
    poses = np.vstack([stretched, rng.uniform(arm.lower, arm.upper, (samples, len(arm.names)))])

    static = np.array([gravity_torque(loaded, q) for q in poses])
    dynamic = np.array(
        [
            inverse(
                loaded,
                q,
                rng.uniform(-arm.velocity, arm.velocity),
                rng.uniform(-acceleration, acceleration, len(arm.names)),
            )
            for q in poses
        ]
    )
    budget = []
    for i, name in enumerate(arm.names):
        worst = int(np.argmax(np.abs(static[:, i])))
        budget.append(
            JointBudget(
                joint=name,
                stall_torque=float(arm.effort[i]),
                worst_static_torque=float(np.abs(static[worst, i])),
                worst_dynamic_torque=float(np.abs(dynamic[:, i]).max()),
                worst_static_pose=poses[worst],
            )
        )
    return budget
