"""Forward kinematics by the product of exponentials.

The screw axes are written in the base frame at the zero pose, so

    T(q) = exp([S1] q1) exp([S2] q2) ... exp([S5] q5) M

where M is the pose of the grasp point at the zero pose (identity rotation).
The tool's x axis is the approach direction.
"""

import numpy as np

from armkit.model import DOF, Arm, Array
from armkit.so3 import screw_exp


def zero_pose_points(arm: Arm) -> tuple[Array, Array]:
    """Position of each joint and of the grasp point at the zero pose."""
    points = np.cumsum(arm.offsets, axis=0)
    return points, points[-1] + arm.tcp


def joint_frames(arm: Arm, q: Array) -> list[Array]:
    """Transform that carries the zero pose of each joint's body to its pose at q."""
    points, _ = zero_pose_points(arm)
    transform = np.eye(4)
    frames = []
    for i in range(DOF):
        transform = transform @ screw_exp(arm.axes[i], points[i], float(q[i]))
        frames.append(transform)
    return frames


def forward(arm: Arm, q: Array) -> Array:
    """4x4 pose of the grasp point in the base frame."""
    _, tcp = zero_pose_points(arm)
    home = np.eye(4)
    home[:3, 3] = tcp
    return np.asarray(joint_frames(arm, q)[-1] @ home)


def position_and_approach(arm: Arm, q: Array) -> tuple[Array, Array]:
    pose = forward(arm, q)
    return pose[:3, 3], pose[:3, 0]
