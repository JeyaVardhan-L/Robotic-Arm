import numpy as np
from hypothesis import given, settings

from armkit import load_arm
from armkit.jacobian import geometric, manipulability, singularities, task
from armkit.kinematics import forward
from tests.strategies import joint_values

ARM = load_arm()
STEP = 1e-6


@settings(max_examples=100, deadline=None)
@given(q=joint_values(ARM))
def test_geometric_jacobian_matches_finite_differences(q: np.ndarray) -> None:
    jac = geometric(ARM, q)
    rotation = forward(ARM, q)[:3, :3]
    for i in range(5):
        dq = np.zeros(5)
        dq[i] = STEP
        ahead, behind = forward(ARM, q + dq), forward(ARM, q - dq)
        linear = (ahead[:3, 3] - behind[:3, 3]) / (2 * STEP)
        spin = (ahead[:3, :3] - behind[:3, :3]) @ rotation.T / (2 * STEP)
        angular = np.array([spin[2, 1], spin[0, 2], spin[1, 0]])
        np.testing.assert_allclose(jac[:, i], [*linear, *angular], atol=1e-7)


def test_bent_arm_is_not_singular() -> None:
    q = np.radians([20.0, 60.0, -70.0, 30.0, -50.0])
    report = singularities(ARM, q)
    assert not report.singular
    assert report.smallest_singular_value > 1e-3
    assert manipulability(ARM, q) > 0


def test_straight_elbow_is_found() -> None:
    q = np.radians([0.0, 60.0, 0.0, 30.0, -50.0])
    assert singularities(ARM, q).elbow


def test_aligned_wrist_is_found_and_loses_rank() -> None:
    q = np.radians([10.0, 60.0, -70.0, 30.0, 0.0])
    assert singularities(ARM, q).wrist
    assert np.linalg.matrix_rank(task(ARM, q), tol=1e-9) == 4


def test_wrist_above_the_waist_axis_is_found() -> None:
    # Choose the shoulder angle that puts the wrist pitch axis over the waist.
    upper, fore = ARM.offsets[2, 0], ARM.offsets[3, 0] + ARM.offsets[4, 0]
    elbow = np.radians(-60.0)
    spread = np.arctan2(fore * np.sin(elbow), upper + fore * np.cos(elbow))
    q = np.array([0.3, np.pi / 2 - spread, elbow, 0.2, -0.4])
    assert singularities(ARM, q).shoulder
