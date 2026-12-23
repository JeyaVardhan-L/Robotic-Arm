import numpy as np

from armkit import load_arm
from armkit.control import Pid, computed_torque, gains_for, gravity_offset
from armkit.dynamics import forward, gravity_torque, mass_matrix

ARM = load_arm()
ARMATURE = np.full(5, 1e-3)


def simulate(torque_of, q0: np.ndarray, seconds: float, dt: float = 0.002) -> np.ndarray:  # type: ignore[no-untyped-def]
    q, qd = q0.copy(), np.zeros(5)
    for _ in range(int(seconds / dt)):
        torque = torque_of(q, qd, dt)
        matrix = mass_matrix(ARM, q) + np.diag(ARMATURE)
        bias = mass_matrix(ARM, q) @ forward(ARM, q, qd, torque)
        qdd = np.linalg.solve(matrix, bias)
        qd = qd + qdd * dt
        q = q + qd * dt
    return q


def test_computed_torque_reaches_the_goal() -> None:
    goal = np.radians([20.0, 60.0, -70.0, 30.0, -20.0])
    zero = np.zeros(5)
    q = simulate(
        lambda q, qd, dt: computed_torque(ARM, q, qd, goal, zero, zero, ARMATURE, 20.0),
        ARM.home,
        1.0,
    )
    np.testing.assert_allclose(q, goal, atol=1e-3)


def test_pid_respects_the_torque_limit_and_does_not_wind_up() -> None:
    pid = Pid(gains_for(np.full(5, 0.01)), limit=np.full(5, 0.05))
    torque = pid.torque(np.zeros(5), np.zeros(5), np.ones(5), np.zeros(5), 0.01)
    np.testing.assert_array_equal(torque, np.full(5, 0.05))
    np.testing.assert_array_equal(pid.integral, np.zeros(5))


def test_gravity_offset_commands_the_droop_in_advance() -> None:
    stiffness = np.full(5, 10.0)
    command = gravity_offset(ARM, ARM.home, stiffness)
    expected = gravity_torque(ARM, ARM.home)
    np.testing.assert_allclose((command - ARM.home) * stiffness, expected, atol=1e-12)
