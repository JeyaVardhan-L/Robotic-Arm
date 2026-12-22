"""Damped least squares inverse kinematics.

An iterative method that needs no assumptions about the geometry. Each step
solves  dq = J' (J J' + lambda^2 I)^-1 error,  which stays bounded near
singularities where a plain pseudo-inverse would not.

With a position-only target the arm has two spare degrees of freedom. They are
used, through the null space of J, to move joints away from their limits
without moving the grasp point.
"""

from dataclasses import dataclass

import numpy as np

from armkit.jacobian import approach_basis, pose_and_jacobian
from armkit.model import DOF, Arm, Array
from armkit.so3 import cross

#: Metres per radian used to weigh direction error against position error.
ANGLE_WEIGHT = 0.1


@dataclass(frozen=True)
class DlsResult:
    q: Array
    converged: bool
    iterations: int
    restarts: int
    position_error: float
    angle_error: float


def _direction_error(current: Array, target: Array) -> tuple[Array, float]:
    """Rotation vector (world) that turns `current` onto `target`, and its angle."""
    normal = cross(current, target)
    sine = float(np.linalg.norm(normal))
    angle = float(np.arctan2(sine, current @ target))
    if sine < 1e-12:
        axis = approach_basis(current)[0]  # parallel or opposite
        return axis * angle, angle
    return normal / sine * angle, angle


def solve(
    arm: Arm,
    position: Array,
    approach: Array | None = None,
    *,
    q0: Array | None = None,
    damping: float = 0.001,
    error_damping: float = 0.5,
    tolerance: float = 1e-6,
    max_iterations: int = 60,
    restarts: int = 20,
    limit_gain: float = 0.2,
    seed: int = 0,
) -> DlsResult:
    """Iterate from `q0`, restarting from random poses until the target is met.

    The damping is `damping**2 + error_damping * |error|**2`: large while far
    from the target, where the linear model is poor, and small close to it.
    `error_damping=0` gives classic constant damping.

    `tolerance` is in metres for position and radians for direction.
    """
    rng = np.random.default_rng(seed)
    position = np.asarray(position, dtype=np.float64)
    if approach is not None:
        approach = np.asarray(approach, dtype=np.float64) / np.linalg.norm(approach)
    middle = (arm.lower + arm.upper) / 2
    span = arm.upper - arm.lower
    q = np.clip(arm.home if q0 is None else q0, arm.lower, arm.upper)
    best: DlsResult | None = None
    iterations = 0

    for attempt in range(restarts + 1):
        for _ in range(max_iterations):
            current, direction, jac = pose_and_jacobian(arm, q)
            position_error = position - current
            if approach is None:
                error, matrix, angle = position_error, jac[:3], 0.0
            else:
                rotation, angle = _direction_error(direction, approach)
                basis = approach_basis(direction)
                error = np.concatenate([position_error, ANGLE_WEIGHT * basis @ rotation])
                matrix = np.vstack([jac[:3], ANGLE_WEIGHT * basis @ jac[3:]])

            distance = float(np.linalg.norm(position_error))
            result = DlsResult(
                q.copy(),
                distance < tolerance and angle < tolerance,
                iterations,
                attempt,
                distance,
                angle,
            )
            if result.converged:
                return result
            if best is None or distance + ANGLE_WEIGHT * angle < (
                best.position_error + ANGLE_WEIGHT * best.angle_error
            ):
                best = result

            squared = damping**2 + error_damping * float(error @ error)
            gram = matrix @ matrix.T + squared * np.eye(len(error))
            step = matrix.T @ np.linalg.solve(gram, error)
            if approach is None:
                null = np.eye(DOF) - np.linalg.pinv(matrix, rcond=1e-6) @ matrix
                step += null @ (limit_gain * (middle - q) / span)
            q = np.clip(q + step, arm.lower, arm.upper)
            iterations += 1
        q = rng.uniform(arm.lower, arm.upper)

    assert best is not None
    return best
