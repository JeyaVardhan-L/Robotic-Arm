import numpy as np
import pytest

from armkit import load_arm
from labs.lab04_pick_and_place import wilson
from labs.pick_place import OUTCOMES, build_segments, execute, sample_trial
from robot.spec import load_spec
from sim.servo import servo_params

ARM = load_arm()
PARAMS = servo_params(load_spec("current"))


def test_wilson_interval() -> None:
    low, high = wilson(50, 100)
    assert [low, high] == pytest.approx([0.4038, 0.5962], abs=1e-4)
    assert wilson(0, 10)[0] == pytest.approx(0.0, abs=1e-12)


def test_every_sampled_task_is_within_reach() -> None:
    rng = np.random.default_rng(3)
    for _ in range(30):
        for segment in build_segments(ARM, sample_trial(rng)):
            assert all(ARM.within_limits(q) for q in segment.path)


def test_a_trial_is_repeatable_and_ends_in_a_known_outcome() -> None:
    trial = sample_trial(np.random.default_rng(0))
    first = execute(ARM, PARAMS, trial)
    assert first.outcome in OUTCOMES
    assert execute(ARM, PARAMS, trial) == first
