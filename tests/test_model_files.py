"""Phase 1 gate: the URDF and the MJCF describe the same robot.

Pinocchio reads the URDF and MuJoCo reads the MJCF, so neither check depends on
the code that wrote the files.
"""

import numpy as np
import pytest

from labs.model_agreement import CONFIGURATIONS, compare
from robot.generate import stale_files
from robot.model import box_mass_props, combine


def test_generated_files_are_up_to_date() -> None:
    assert stale_files() == []


def test_urdf_and_mjcf_agree_at_random_poses() -> None:
    for name, worst in compare(CONFIGURATIONS).items():
        assert worst < 1e-8, name


def test_combining_two_half_boxes_gives_the_whole_box() -> None:
    whole = box_mass_props(2.0, np.zeros(3), (0.4, 0.2, 0.1))
    halves = [box_mass_props(1.0, np.array([x, 0.0, 0.0]), (0.2, 0.2, 0.1)) for x in (-0.1, 0.1)]
    joined = combine(halves)
    assert joined.mass == pytest.approx(whole.mass)
    np.testing.assert_allclose(joined.inertia, whole.inertia, atol=1e-12)
