import mujoco
import numpy as np
import pytest

from armkit import load_arm
from armkit.dynamics import gravity_torque, mass_matrix
from armkit.kinematics import position_and_approach
from sim.base import Cylinder, Scene, Simulator
from sim.mujoco import MujocoSimulator

ARM = load_arm()


def test_tool_position_matches_our_kinematics() -> None:
    sim: Simulator = MujocoSimulator()
    q = np.radians([20.0, 60.0, -70.0, 30.0, -50.0])
    sim.reset(q)
    np.testing.assert_allclose(sim.tool_position(), position_and_approach(ARM, q)[0], atol=1e-8)


def test_gravity_torque_from_our_model_holds_the_arm_still() -> None:
    sim = MujocoSimulator(Scene(floor=False, payload=0.05))
    q = np.radians([0.0, 40.0, -30.0, 45.0, 20.0])
    sim.reset(q, opening=0.0)
    loaded = ARM.with_payload(0.05)
    for _ in range(200):
        sim.step(gravity_torque(loaded, sim.positions()))
    np.testing.assert_allclose(sim.positions(), q, atol=1e-3)


def test_mass_matrix_matches_ours() -> None:
    # The arm block of the full matrix is the matrix with the fingers held still.
    sim = MujocoSimulator()
    q = np.radians([0.0, 50.0, -60.0, 30.0, -20.0])
    sim.reset(q, opening=0.0)
    full = np.zeros((sim.model.nv, sim.model.nv))
    mujoco.mj_fullM(sim.model, sim.data, full)
    np.testing.assert_allclose(full[:5, :5], mass_matrix(ARM, q), atol=1e-8)


def test_reset_restores_objects_and_they_rest_on_the_floor() -> None:
    sim = MujocoSimulator(Scene(objects=(Cylinder(x=0.15, y=0.05),)))
    sim.reset(ARM.home)
    for _ in range(200):
        sim.step(gravity_torque(ARM, sim.positions()))
    position, up = sim.object_pose()
    np.testing.assert_allclose(position, [0.15, 0.05, 0.025], atol=1e-3)
    assert up[2] == pytest.approx(1.0, abs=1e-3)
