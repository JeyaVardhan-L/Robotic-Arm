"""Our Newton-Euler code against Pinocchio, which reads the URDF."""

import numpy as np
import pinocchio as pin
import pytest
from hypothesis import given, settings
from hypothesis import strategies as st

from armkit import load_arm
from armkit.dynamics import energy, forward, inverse, mass_matrix
from armkit.torque_budget import torque_budget
from robot.generate import OUT
from tests.strategies import joint_values

ARM = load_arm()
rates = st.lists(st.floats(-6.0, 6.0), min_size=5, max_size=5).map(np.array)


@pytest.fixture(scope="module")
def reference() -> pin.Model:
    full = pin.buildModelFromUrdf(str(OUT / "arm.urdf"))
    fingers = [full.getJointId(f"finger_{side}_joint") for side in ("left", "right")]
    return pin.buildReducedModel(full, fingers, pin.neutral(full))


@settings(max_examples=300, deadline=None)
@given(q=joint_values(ARM), qd=rates, qdd=rates)
def test_inverse_dynamics_matches_pinocchio(
    reference: pin.Model, q: np.ndarray, qd: np.ndarray, qdd: np.ndarray
) -> None:
    expected = pin.rnea(reference, reference.createData(), q, qd, qdd)
    np.testing.assert_allclose(inverse(ARM, q, qd, qdd), expected, atol=1e-7)


@settings(max_examples=100, deadline=None)
@given(q=joint_values(ARM))
def test_mass_matrix_matches_pinocchio_and_is_positive(reference: pin.Model, q: np.ndarray) -> None:
    matrix = mass_matrix(ARM, q)
    upper = np.triu(pin.crba(reference, reference.createData(), q))
    np.testing.assert_allclose(np.triu(matrix), upper, atol=1e-8)
    assert np.linalg.eigvalsh(matrix).min() > 0


@settings(max_examples=50, deadline=None)
@given(q=joint_values(ARM), qd=rates, torque=rates)
def test_forward_dynamics_inverts_inverse(
    q: np.ndarray, qd: np.ndarray, torque: np.ndarray
) -> None:
    qdd = forward(ARM, q, qd, torque * 0.1)
    np.testing.assert_allclose(inverse(ARM, q, qd, qdd), torque * 0.1, atol=1e-8)


def test_energy_is_conserved_without_applied_torque() -> None:
    q, qd = ARM.home.copy(), np.zeros(5)
    start = sum(energy(ARM, q, qd))
    dt = 2e-4

    def rate(state: np.ndarray) -> np.ndarray:
        return np.concatenate([state[5:], forward(ARM, state[:5], state[5:], np.zeros(5))])

    state = np.concatenate([q, qd])
    for _ in range(500):
        k1 = rate(state)
        k2 = rate(state + dt / 2 * k1)
        k3 = rate(state + dt / 2 * k2)
        k4 = rate(state + dt * k3)
        state = state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    assert np.abs(state[5:]).max() > 0.5, "the arm should have fallen"
    assert sum(energy(ARM, state[:5], state[5:])) == pytest.approx(start, abs=1e-6)


def test_payload_raises_shoulder_torque() -> None:
    empty = torque_budget(ARM, samples=200)
    loaded = torque_budget(ARM, payload=0.1, samples=200)
    assert loaded[1].worst_static_torque > empty[1].worst_static_torque
    assert empty[0].worst_static_torque == pytest.approx(0.0, abs=1e-9), "waist axis is vertical"
