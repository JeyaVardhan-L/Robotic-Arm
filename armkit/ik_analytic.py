"""Closed-form inverse kinematics for a grasp point and an approach direction.

The arm has five joints, so it cannot take an arbitrary 6D pose. Position (3)
plus approach direction (2) is what it can do, and that fixes the solution up
to a few discrete branches:

1. Step back from the target along the approach direction by the tool length.
   That point is on the wrist pitch axis, and because the wrist roll axis passes
   through it, only waist, shoulder and elbow move it.
2. Solve the waist (2 branches: facing the point or facing away) and the
   shoulder and elbow as a planar two-link arm (2 branches).
3. Solve roll and pitch for the direction (2 branches).

The rotation of the jaws about the approach direction cannot be chosen. It is
reported with each solution as `jaw_angle`.

A sideways offset of the arm from the waist axis, a forward offset of the
shoulder and elbows that are not on a straight line are all handled. The
approach assumes that the roll axis meets the pitch axis and that the tool lies
on the roll axis; other geometry raises `UnsupportedGeometry`.
"""

from dataclasses import dataclass

import numpy as np

from armkit.jacobian import approach_basis
from armkit.kinematics import position_and_approach
from armkit.model import Arm, Array
from armkit.so3 import rotation

EPS = 1e-9
X = np.array([1.0, 0.0, 0.0])
Y = np.array([0.0, 1.0, 0.0])
Z = np.array([0.0, 0.0, 1.0])
EXPECTED_AXES = np.array([Z, -Y, -Y, X, -Y])


class UnsupportedGeometry(ValueError):
    """The arm does not satisfy the assumptions of the closed form."""


@dataclass(frozen=True)
class Solution:
    q: Array
    waist_branch: str  # "front" or "back"
    elbow_branch: str  # "positive" or "negative" bend
    wrist_branch: str  # "positive" or "negative" pitch
    within_limits: bool
    waist_free: bool  # wrist centre on the waist axis
    roll_free: bool  # hand in line with the roll axis
    jaw_angle: float  # rotation of the jaws about the approach direction, rad


@dataclass(frozen=True)
class _Geometry:
    shoulder: Array  # position of the shoulder joint at q = 0
    lateral: float  # sideways offset of the arm plane from the waist axis
    upper: float
    upper_angle: float
    fore: float
    fore_angle: float
    tool: float


def _geometry(arm: Arm) -> _Geometry:
    if not np.allclose(arm.axes, EXPECTED_AXES, atol=EPS):
        raise UnsupportedGeometry("joint axes are not waist z, pitch, pitch, roll x, pitch")
    o = arm.offsets
    if np.any(np.abs(o[4, 1:]) > EPS):
        raise UnsupportedGeometry("the wrist roll axis does not meet the wrist pitch axis")
    if np.any(np.abs(arm.tcp[1:]) > EPS) or arm.tcp[0] <= 0:
        raise UnsupportedGeometry("the grasp point is not on the roll axis, ahead of the wrist")
    shoulder = o[0] + o[1]
    upper = o[2][[0, 2]]
    fore = (o[3] + o[4])[[0, 2]]
    return _Geometry(
        shoulder=shoulder,
        lateral=float(shoulder[1] + o[2, 1] + o[3, 1]),
        upper=float(np.hypot(*upper)),
        upper_angle=float(np.arctan2(upper[1], upper[0])),
        fore=float(np.hypot(*fore)),
        fore_angle=float(np.arctan2(fore[1], fore[0])),
        tool=float(arm.tcp[0]),
    )


def _fit(angle: float, lower: float, upper: float) -> float:
    """The equivalent angle inside the limits if there is one, else in (-pi, pi]."""
    wrapped = float(np.arctan2(np.sin(angle), np.cos(angle)))
    for candidate in (wrapped, wrapped + 2 * np.pi, wrapped - 2 * np.pi):
        if lower - 1e-9 <= candidate <= upper + 1e-9:
            return candidate
    return wrapped


def jaw_angle(arm: Arm, q: Array) -> float:
    """Angle of the jaw opening axis about the approach direction.

    Zero means the jaws open horizontally (or along +y when pointing straight
    up or down).
    """
    approach = position_and_approach(arm, q)[1]
    hand = (
        rotation(Z, q[0])
        @ rotation(-Y, q[1] + q[2])
        @ rotation(X, q[3])
        @ rotation(-Y, q[4])
    )  # fmt: skip
    u, v = approach_basis(approach)
    return float(np.arctan2(hand[:, 1] @ v, hand[:, 1] @ u))


def solve(
    arm: Arm,
    position: Array,
    approach: Array,
    *,
    include_out_of_limits: bool = False,
    free_roll: float = 0.0,
) -> list[Solution]:
    """Every joint configuration that reaches `position` pointing along `approach`.

    Returns an empty list when the target cannot be reached. `free_roll` is the
    roll angle to use when the direction does not determine it.
    """
    geo = _geometry(arm)
    position = np.asarray(position, dtype=np.float64)
    norm = float(np.linalg.norm(approach))
    if not np.isfinite(position).all() or not np.isfinite(norm) or norm < EPS:
        raise ValueError("target must be finite with a non-zero approach direction")
    approach = np.asarray(approach, dtype=np.float64) / norm

    wrist = position - geo.tool * approach
    radial_squared = wrist[0] ** 2 + wrist[1] ** 2 - geo.lateral**2
    if radial_squared < -EPS:
        return []
    radial = float(np.sqrt(max(radial_squared, 0.0)))
    waist_free = bool(np.hypot(wrist[0], wrist[1]) < 1e-9)

    solutions: list[Solution] = []
    for waist_branch, r in (("front", radial), ("back", -radial)):
        if waist_free:
            heading = float(np.arctan2(approach[1], approach[0]))
            q1 = heading if waist_branch == "front" else heading + np.pi
        else:
            q1 = float(np.arctan2(wrist[1], wrist[0]) - np.arctan2(geo.lateral, r))
        along = r - geo.shoulder[0]
        height = wrist[2] - geo.shoulder[2]
        cos_bend = (along**2 + height**2 - geo.upper**2 - geo.fore**2) / (2 * geo.upper * geo.fore)
        if abs(cos_bend) > 1 + 1e-9:
            continue
        bend = float(np.arccos(np.clip(cos_bend, -1.0, 1.0)))
        for elbow_branch, gamma in (("positive", bend), ("negative", -bend)):
            upper_elevation = np.arctan2(height, along) - np.arctan2(
                geo.fore * np.sin(gamma), geo.upper + geo.fore * np.cos(gamma)
            )
            q2 = upper_elevation - geo.upper_angle
            q3 = gamma - geo.fore_angle + geo.upper_angle
            forearm = rotation(Z, q1) @ rotation(-Y, q2 + q3)
            local = forearm.T @ approach
            sine = float(np.hypot(local[1], local[2]))
            roll_free = sine < 1e-9
            for wrist_branch, sign in (("positive", 1.0), ("negative", -1.0)):
                if roll_free:
                    q4 = free_roll
                    q5 = float(np.arctan2(0.0, local[0]))
                else:
                    q4 = float(np.arctan2(-sign * local[1], sign * local[2]))
                    q5 = float(np.arctan2(sign * sine, local[0]))
                q = np.array(
                    [
                        _fit(angle, lo, hi)
                        for angle, lo, hi in zip(
                            (q1, q2, q3, q4, q5), arm.lower, arm.upper, strict=True
                        )
                    ]
                )
                solution = Solution(
                    q=q,
                    waist_branch=waist_branch,
                    elbow_branch=elbow_branch,
                    wrist_branch=wrist_branch,
                    within_limits=arm.within_limits(q),
                    waist_free=waist_free,
                    roll_free=roll_free,
                    jaw_angle=jaw_angle(arm, q),
                )
                duplicate = any(np.allclose(q, s.q, atol=1e-9) for s in solutions)
                if not duplicate and (solution.within_limits or include_out_of_limits):
                    solutions.append(solution)
    return solutions
