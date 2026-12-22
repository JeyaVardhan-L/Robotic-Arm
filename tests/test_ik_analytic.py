from dataclasses import replace

import numpy as np
import pytest
from hypothesis import assume, given, settings
from hypothesis import strategies as st

from armkit import Arm, load_arm
from armkit.ik_analytic import UnsupportedGeometry, solve
from armkit.kinematics import position_and_approach
from tests.strategies import joint_values

ARM = load_arm()
TOLERANCE_M = 1e-6


def assert_all_reach(arm: Arm, q: np.ndarray) -> None:
    position, approach = position_and_approach(arm, q)
    solutions = solve(arm, position, approach, include_out_of_limits=True)
    assert solutions
    for s in solutions:
        got_position, got_approach = position_and_approach(arm, s.q)
        assert np.linalg.norm(got_position - position) < TOLERANCE_M
        np.testing.assert_allclose(got_approach, approach, atol=1e-6)


@settings(max_examples=500, deadline=None)
@given(q=joint_values(ARM))
def test_every_branch_reaches_the_target(q: np.ndarray) -> None:
    assert_all_reach(ARM, q)


@settings(max_examples=500, deadline=None)
@given(q=joint_values(ARM))
def test_the_original_configuration_is_among_the_solutions(q: np.ndarray) -> None:
    # Away from singularities, where the answer is not unique.
    assume(abs(np.sin(q[4])) > 1e-3 and abs(np.sin(q[2])) > 1e-3)
    position, approach = position_and_approach(ARM, q)
    assume(np.hypot(*(position - ARM.tcp[0] * approach)[:2]) > 1e-3)
    solutions = solve(ARM, position, approach)
    assert any(np.allclose(s.q, q, atol=1e-6) for s in solutions)
    assert all(ARM.within_limits(s.q) for s in solutions)


offsets = st.floats(-0.02, 0.02)


@settings(max_examples=200, deadline=None)
@given(q=joint_values(ARM), dx=offsets, dy=offsets, dz=offsets, fz=offsets)
def test_offsets_in_the_arm_are_handled(
    q: np.ndarray, dx: float, dy: float, dz: float, fz: float
) -> None:
    moved = ARM.offsets.copy()
    moved[1, :2] += (dx, dy)  # shoulder forward and sideways
    moved[2, 1:] += (dy, dz)  # elbow off the line of the upper arm
    moved[3, 2] += fz  # roll axis above the elbow
    assert_all_reach(replace(ARM, offsets=moved), q)


def test_unsupported_geometry_is_reported() -> None:
    moved = ARM.offsets.copy()
    moved[4, 2] = 0.01
    with pytest.raises(UnsupportedGeometry, match="roll axis"):
        solve(replace(ARM, offsets=moved), np.array([0.2, 0.0, 0.1]), np.array([1.0, 0.0, 0.0]))


@pytest.mark.parametrize("target", [(2.0, 0.0, 0.1), (0.0, 0.0, 2.0), (0.3, 0.3, -0.5)])
def test_far_targets_are_rejected(target: tuple[float, float, float]) -> None:
    assert solve(ARM, np.array(target), np.array([0.0, 0.0, -1.0])) == []


def test_bad_input_raises() -> None:
    with pytest.raises(ValueError):
        solve(ARM, np.array([np.nan, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]))
    with pytest.raises(ValueError):
        solve(ARM, np.zeros(3), np.zeros(3))


def test_eight_branches_exist_before_limits() -> None:
    q = np.radians([20.0, 60.0, -70.0, 30.0, -50.0])
    position, approach = position_and_approach(ARM, q)
    solutions = solve(ARM, position, approach, include_out_of_limits=True)
    assert len(solutions) == 8
    jaw = {round(s.jaw_angle, 6) for s in solutions}
    assert len(jaw) > 1, "branches give different jaw rotations"


@pytest.mark.parametrize(
    "degrees",
    [(10, 60, -70, 30, 0), (10, 90, 0, 30, -50), (0, 45, -90, 0, 90)],
)
def test_singular_poses_are_solved(degrees: tuple[int, ...]) -> None:
    assert_all_reach(ARM, np.radians(degrees))
