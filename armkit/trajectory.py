"""Joint-space trajectories that respect velocity and acceleration limits.

A move is a straight line in joint space, q(t) = start + s(t) (goal - start),
so every joint starts and stops together. The planners differ only in the time
law s(t), which runs from 0 to 1:

- minimum jerk: a quintic, smooth in acceleration, slower for the same limits
- trapezoidal: constant acceleration, cruise, constant deceleration
"""

from dataclasses import dataclass
from itertools import pairwise
from typing import Literal

import numpy as np

from armkit.model import DEFAULT_ACCELERATION, Array

Profile = Literal["minimum_jerk", "trapezoidal"]

# Peak derivatives of 10 t^3 - 15 t^4 + 6 t^5 over 0..1.
_MJ_PEAK_VELOCITY = 1.875
_MJ_PEAK_ACCELERATION = 10.0 / np.sqrt(3.0)


@dataclass(frozen=True)
class Trajectory:
    start: Array
    goal: Array
    duration: float
    profile: Profile
    ramp: float = 0.0  # acceleration time of the trapezoidal profile

    def _law(self, t: float) -> tuple[float, float, float]:
        """s, ds/dt and d2s/dt2 at time t."""
        total = self.duration
        if total == 0.0 or t >= total:
            return 1.0, 0.0, 0.0
        if t <= 0.0:
            return 0.0, 0.0, 0.0
        if self.profile == "minimum_jerk":
            u = t / total
            return (
                u**3 * (10 - 15 * u + 6 * u * u),
                30 * u * u * (1 - u) ** 2 / total,
                60 * u * (1 - u) * (1 - 2 * u) / total**2,
            )
        ramp = self.ramp
        peak = 1.0 / (total - ramp)
        accel = peak / ramp
        if t < ramp:
            return 0.5 * accel * t * t, accel * t, accel
        if t <= total - ramp:
            return peak * (t - ramp / 2), peak, 0.0
        left = total - t
        return 1.0 - 0.5 * accel * left * left, accel * left, -accel

    def sample(self, t: float) -> tuple[Array, Array, Array]:
        """Position, velocity and acceleration at time t; holds still outside the move."""
        s, sd, sdd = self._law(t)
        delta = self.goal - self.start
        return self.start + s * delta, sd * delta, sdd * delta


def plan(
    start: Array,
    goal: Array,
    velocity_limit: Array,
    acceleration_limit: Array | float = DEFAULT_ACCELERATION,
    profile: Profile = "minimum_jerk",
) -> Trajectory:
    """The fastest move of the given shape that stays within both limits."""
    start = np.asarray(start, dtype=np.float64)
    goal = np.asarray(goal, dtype=np.float64)
    acceleration_limit = np.broadcast_to(acceleration_limit, start.shape)
    velocity_limit = np.broadcast_to(velocity_limit, start.shape)
    if np.any(velocity_limit <= 0) or np.any(acceleration_limit <= 0):
        raise ValueError("limits must be positive")
    distance = np.abs(goal - start)
    moving = distance > 1e-12
    if not moving.any():
        return Trajectory(start, goal, 0.0, profile)
    # Limits on ds/dt and d2s/dt2 set by the most restrictive joint.
    v = float(np.min(velocity_limit[moving] / distance[moving]))
    a = float(np.min(acceleration_limit[moving] / distance[moving]))

    if profile == "minimum_jerk":
        duration = max(_MJ_PEAK_VELOCITY / v, float(np.sqrt(_MJ_PEAK_ACCELERATION / a)))
        return Trajectory(start, goal, duration, profile)
    if v * v >= a:  # the cruise speed is never reached
        ramp = float(np.sqrt(1.0 / a))
        return Trajectory(start, goal, 2 * ramp, profile, ramp)
    ramp = v / a
    return Trajectory(start, goal, 1.0 / v + ramp, profile, ramp)


@dataclass(frozen=True)
class Sequence:
    """Moves played one after another, holding still for `dwell` after each."""

    moves: tuple[Trajectory, ...]
    dwell: float = 0.0

    @property
    def duration(self) -> float:
        return sum(move.duration + self.dwell for move in self.moves)

    def sample(self, t: float) -> tuple[Array, Array, Array]:
        for move in self.moves[:-1]:
            if t < move.duration + self.dwell:
                return move.sample(t)
            t -= move.duration + self.dwell
        return self.moves[-1].sample(t)


def through(
    poses: list[Array],
    velocity_limit: Array,
    acceleration_limit: float = DEFAULT_ACCELERATION,
    profile: Profile = "minimum_jerk",
    dwell: float = 0.0,
) -> Sequence:
    """Stop-and-go motion through a list of poses."""
    moves = tuple(
        plan(a, b, velocity_limit, acceleration_limit, profile) for a, b in pairwise(poses)
    )
    return Sequence(moves, dwell)
