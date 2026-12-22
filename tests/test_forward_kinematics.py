import numpy as np
import pinocchio as pin
import pytest
from hypothesis import given, settings

from armkit import load_arm
from armkit.kinematics import forward
from robot.generate import OUT
from tests.strategies import joint_values

ARM = load_arm()


@pytest.fixture(scope="module")
def pinocchio_model() -> pin.Model:
    full = pin.buildModelFromUrdf(str(OUT / "arm.urdf"))
    fingers = [full.getJointId(f"finger_{side}_joint") for side in ("left", "right")]
    return pin.buildReducedModel(full, fingers, pin.neutral(full))


def test_zero_pose_is_fully_extended() -> None:
    pose = forward(ARM, np.zeros(5))
    reach = ARM.offsets[:, 0].sum() + ARM.tcp[0]
    np.testing.assert_allclose(pose[:3, 3], [reach, 0.0, ARM.offsets[:, 2].sum()], atol=1e-12)
    np.testing.assert_allclose(pose[:3, :3], np.eye(3), atol=1e-12)


@settings(max_examples=200, deadline=None)
@given(q=joint_values(ARM))
def test_matches_pinocchio(pinocchio_model: pin.Model, q: np.ndarray) -> None:
    data = pinocchio_model.createData()
    pin.framesForwardKinematics(pinocchio_model, data, q)
    expected = data.oMf[pinocchio_model.getFrameId("tcp")].homogeneous
    np.testing.assert_allclose(forward(ARM, q), expected, atol=1e-8)


@settings(max_examples=100, deadline=None)
@given(q=joint_values(ARM))
def test_rotation_stays_orthonormal(q: np.ndarray) -> None:
    r = forward(ARM, q)[:3, :3]
    np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
    assert np.linalg.det(r) == pytest.approx(1.0)
