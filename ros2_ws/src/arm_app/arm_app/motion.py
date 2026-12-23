"""Joint targets for the task, from the closed-form inverse kinematics in armkit."""

import numpy as np

from armkit.ik_analytic import solve
from armkit.model import Arm, Array

DOWN = np.array([0.0, 0.0, -1.0])


def joints_for(arm: Arm, point: tuple[float, ...], near: Array) -> Array | None:
    """The in-limits solution closest to `near` with the tool pointing down."""
    solutions = solve(arm, np.array(point), DOWN)
    if not solutions:
        return None
    return min((s.q for s in solutions), key=lambda q: float(np.abs(q - near).sum()))


def straight(
    arm: Arm, start: tuple[float, ...], end: tuple[float, ...], near: Array, steps: int = 20
) -> list[Array] | None:
    """Joint waypoints along a straight tool path with minimum-jerk spacing."""
    a, b = np.array(start), np.array(end)
    path: list[Array] = []
    for u in np.linspace(0.0, 1.0, steps + 1)[1:]:
        s = u**3 * (10 - 15 * u + 6 * u * u)
        q = joints_for(arm, tuple(a + s * (b - a)), path[-1] if path else near)
        if q is None:
            return None
        path.append(q)
    return path
