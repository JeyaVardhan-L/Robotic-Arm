import numpy as np
import pytest

from robot.spec import load_spec
from sim.servo import FRAME_S, ServoBank, ServoParams, servo_params

PARAMS = servo_params(load_spec())
DT = 0.001
ZERO = np.zeros(5)


def settle(bank: ServoBank, q: np.ndarray, qd: np.ndarray, seconds: float = 0.5) -> np.ndarray:
    torque = ZERO
    for _ in range(int(seconds / DT)):
        torque = bank.torque(q, qd, DT)
    return torque


def test_no_torque_inside_the_backlash() -> None:
    bank = ServoBank(PARAMS, ZERO)
    np.testing.assert_array_equal(settle(bank, PARAMS.backlash * 0.4, ZERO), ZERO)


def test_commands_inside_the_deadband_are_ignored() -> None:
    bank = ServoBank(PARAMS, ZERO)
    bank.command(PARAMS.deadband * 0.9)
    settle(bank, ZERO, ZERO)
    np.testing.assert_array_equal(bank.setpoint, ZERO)


def test_torque_grows_with_error_up_to_stall() -> None:
    bank = ServoBank(PARAMS.ideal(), ZERO)
    q = -np.radians(np.full(5, 1.0))
    np.testing.assert_allclose(settle(bank, q, ZERO), PARAMS.stiffness * np.radians(1.0))
    bank.command(np.ones(5))
    np.testing.assert_allclose(settle(bank, ZERO, ZERO), PARAMS.stall_torque)


def test_torque_falls_with_speed_but_not_when_back_driven() -> None:
    def driven(qd: np.ndarray) -> np.ndarray:
        bank = ServoBank(PARAMS.ideal(), ZERO)
        bank.command(np.ones(5))
        return settle(bank, ZERO, qd)

    assert np.all(driven(PARAMS.no_load_speed) <= 0), "no driving torque at no-load speed"
    np.testing.assert_allclose(driven(-PARAMS.no_load_speed), PARAMS.stall_torque)


def test_commands_wait_for_the_next_frame() -> None:
    bank = ServoBank(PARAMS.ideal(), ZERO)
    bank.command(np.ones(5))
    steps = round(FRAME_S / DT)
    for _ in range(steps - 1):
        bank.torque(ZERO, ZERO, DT)
    np.testing.assert_array_equal(bank.setpoint, ZERO)
    bank.torque(ZERO, ZERO, DT)
    assert np.all(bank.setpoint > 0)


def test_set_point_moves_no_faster_than_the_servo() -> None:
    bank = ServoBank(PARAMS.ideal(), ZERO, frame=DT)
    bank.command(np.full(5, 1.0))
    q = ZERO.copy()
    for _ in range(100):
        bank.torque(q, ZERO, DT)
        q = bank.setpoint.copy()  # a joint that follows perfectly
    assert np.all(q <= PARAMS.no_load_speed * 0.1 + 1e-9)
    assert q == pytest.approx(np.minimum(PARAMS.no_load_speed * 0.1, 1.0))


def test_an_unloaded_joint_reaches_the_rated_speed() -> None:
    bank = ServoBank(PARAMS.ideal(), ZERO)
    bank.command(np.full(5, 3.0))
    q, qd, fastest = ZERO.copy(), ZERO.copy(), ZERO.copy()
    for _ in range(int(0.5 / DT)):
        qd += bank.torque(q, qd, DT) / PARAMS.armature * DT
        q += qd * DT
        fastest = np.maximum(fastest, qd)
    np.testing.assert_array_less(0.85 * PARAMS.no_load_speed, fastest)
    np.testing.assert_array_less(fastest, 1.05 * PARAMS.no_load_speed)


def test_parameters_come_from_the_specification() -> None:
    assert isinstance(PARAMS, ServoParams)
    assert PARAMS.stall_torque[0] == pytest.approx(9.4 * 0.0980665)
    assert PARAMS.stiffness[0] == pytest.approx(PARAMS.stall_torque[0] / np.radians(5))
