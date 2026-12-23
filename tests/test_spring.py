import numpy as np
import pytest
from hypothesis import given
from hypothesis import strategies as st

from sim.spring import RubberBand

BAND = RubberBand(stiffness=100.0, free_length=0.02)


@given(angle=st.floats(0.0, np.pi))
def test_torque_is_the_slope_of_the_stored_energy(angle: float) -> None:
    def energy(q: float) -> float:
        return 0.5 * BAND.stiffness * max(BAND.length(q) - BAND.free_length, 0.0) ** 2

    step = 1e-6
    numeric = -(energy(angle + step) - energy(angle - step)) / (2 * step)
    assert BAND.torque(angle) == pytest.approx(numeric, abs=1e-6)


def test_it_supports_the_arm_on_both_sides_of_upright() -> None:
    assert BAND.torque(0.3) > 0 > BAND.torque(np.pi - 0.3)
    assert BAND.torque(np.pi / 2) == pytest.approx(0.0, abs=1e-12)


def test_a_slack_band_does_nothing() -> None:
    assert RubberBand(stiffness=100.0, free_length=1.0).torque(0.5) == 0.0
