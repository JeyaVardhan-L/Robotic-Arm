import numpy as np
import pytest
from hypothesis import given, settings
from hypothesis import strategies as st

from armkit import load_arm
from armkit.trajectory import Profile, plan, through
from tests.strategies import joint_values

ARM = load_arm()
PROFILES: tuple[Profile, ...] = ("minimum_jerk", "trapezoidal")


@pytest.mark.parametrize("profile", PROFILES)
@settings(max_examples=100, deadline=None)
@given(start=joint_values(ARM), goal=joint_values(ARM), acceleration=st.floats(0.5, 50.0))
def test_limits_ends_and_continuity(
    profile: Profile, start: np.ndarray, goal: np.ndarray, acceleration: float
) -> None:
    move = plan(start, goal, ARM.velocity, acceleration, profile)
    times = np.linspace(0.0, move.duration, 400)
    q, qd, qdd = (np.array(x) for x in zip(*(move.sample(t) for t in times), strict=True))
    assert np.all(np.abs(qd) <= ARM.velocity + 1e-9)
    assert np.all(np.abs(qdd) <= acceleration + 1e-9)
    np.testing.assert_allclose(q[0], start, atol=1e-12)
    np.testing.assert_allclose(q[-1], goal, atol=1e-12)
    np.testing.assert_allclose(qd[[0, -1]], 0.0, atol=1e-12)
    # Position changes no faster than the velocity limit allows.
    step = times[1] - times[0]
    assert np.all(np.abs(np.diff(q, axis=0)) <= ARM.velocity * step + 1e-9)


@pytest.mark.parametrize("profile", PROFILES)
def test_velocity_is_the_derivative_of_position(profile: Profile) -> None:
    move = plan(np.zeros(5), np.ones(5), ARM.velocity, 8.0, profile)
    for t in np.linspace(0.05, 0.95, 19) * move.duration:
        numeric = (move.sample(t + 1e-6)[0] - move.sample(t - 1e-6)[0]) / 2e-6
        np.testing.assert_allclose(move.sample(t)[1], numeric, atol=1e-4)


def test_trapezoid_is_faster_than_minimum_jerk() -> None:
    times = [plan(np.zeros(5), np.ones(5), ARM.velocity, 8.0, p).duration for p in PROFILES]
    assert times[1] < times[0]


def test_no_motion_takes_no_time() -> None:
    assert plan(ARM.home, ARM.home, ARM.velocity).duration == 0.0


def test_bad_limits_raise() -> None:
    with pytest.raises(ValueError):
        plan(np.zeros(5), np.ones(5), np.zeros(5))


def test_sequence_passes_through_every_pose() -> None:
    poses = [ARM.home, np.zeros(5), ARM.upper, ARM.home]
    path = through(poses, ARM.velocity, dwell=0.2)
    t = 0.0
    for move, goal in zip(path.moves, poses[1:], strict=True):
        t += move.duration + 0.1  # half way through the pause
        np.testing.assert_allclose(path.sample(t)[0], goal, atol=1e-12)
        t += 0.1
    assert path.duration == pytest.approx(t)
