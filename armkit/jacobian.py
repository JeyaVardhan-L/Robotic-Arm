"""Jacobians, manipulability and singularity checks.

The arm has five joints, so the task it can fully control has five dimensions:
three of position and two of approach direction. Both Jacobians here are about
the grasp point, in the base frame.
"""

from dataclasses import dataclass

import numpy as np

from armkit.kinematics import joint_frames, position_and_approach, zero_pose_points
from armkit.model import DOF, Arm, Array
from armkit.so3 import cross, rotation


def pose_and_jacobian(arm: Arm, q: Array) -> tuple[Array, Array, Array]:
    """Grasp point, approach direction and 6x5 Jacobian from one pass down the chain."""
    points, home = zero_pose_points(arm)
    r, p = np.eye(3), np.zeros(3)  # motion of the joints passed so far
    axes, origins = np.empty((DOF, 3)), np.empty((DOF, 3))
    for i in range(DOF):
        axes[i] = r @ arm.axes[i]
        origins[i] = r @ points[i] + p
        step = rotation(arm.axes[i], float(q[i]))
        p = p + r @ (points[i] - step @ points[i])
        r = r @ step
    tcp = r @ home + p
    jac = np.zeros((6, DOF))
    jac[:3] = cross(axes, tcp - origins).T
    jac[3:] = axes.T
    return tcp, r[:, 0].copy(), jac


def geometric(arm: Arm, q: Array) -> Array:
    """6x5: linear velocity of the grasp point, then angular velocity of the hand."""
    return pose_and_jacobian(arm, q)[2]


def approach_basis(approach: Array) -> Array:
    """Two unit vectors perpendicular to the approach direction, as rows."""
    helper = np.array([0.0, 0.0, 1.0]) if abs(approach[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = cross(helper, approach)
    u /= np.linalg.norm(u)
    return np.stack([u, cross(approach, u)])


def task(arm: Arm, q: Array, length: float = 0.1) -> Array:
    """5x5 Jacobian of position and approach direction.

    The two rotation rows are multiplied by `length` (metres) so that all rows
    are in metres per radian and singular values can be compared.
    """
    jac = geometric(arm, q)
    _, approach = position_and_approach(arm, q)
    rotation_rows = approach_basis(approach) @ jac[3:]
    return np.vstack([jac[:3], length * rotation_rows])


def manipulability(arm: Arm, q: Array) -> float:
    """Yoshikawa's measure for positioning the grasp point."""
    linear = geometric(arm, q)[:3]
    return float(np.sqrt(max(np.linalg.det(linear @ linear.T), 0.0)))


@dataclass(frozen=True)
class SingularityReport:
    smallest_singular_value: float
    shoulder: bool  # wrist centre on the waist axis: the waist angle is free
    elbow: bool  # arm straight or fully folded: cannot move along the arm
    wrist: bool  # hand in line with the roll axis: the roll angle is free

    @property
    def singular(self) -> bool:
        return self.shoulder or self.elbow or self.wrist


def singularities(arm: Arm, q: Array, tolerance: float = 1e-3) -> SingularityReport:
    points, _ = zero_pose_points(arm)
    frames = joint_frames(arm, q)
    wrist = frames[3][:3, :3] @ points[4] + frames[3][:3, 3]
    upper = points[2] - points[1]
    fore = points[4] - points[2]
    bend = float(q[2]) + np.arctan2(fore[2], fore[0]) - np.arctan2(upper[2], upper[0])
    sigma = np.linalg.svd(task(arm, q), compute_uv=False)
    return SingularityReport(
        smallest_singular_value=float(sigma[-1]),
        shoulder=bool(np.hypot(wrist[0], wrist[1]) < tolerance),
        elbow=bool(abs(np.sin(bend)) < tolerance),
        wrist=bool(abs(np.sin(q[4])) < tolerance),
    )
