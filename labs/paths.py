"""The reference motion shared by the tracking and controller experiments."""

import numpy as np

from armkit.model import Arm
from armkit.trajectory import Sequence, through

BASE_DEG = (0.0, 90.0, -90.0, 0.0, -30.0)
#: Poses visited one after another, degrees.
PATH_DEG = (
    BASE_DEG,
    (50.0, 60.0, -60.0, 40.0, -60.0),
    (-40.0, 110.0, -120.0, -40.0, 0.0),
    (20.0, 50.0, -30.0, 0.0, -45.0),
    BASE_DEG,
)


def reference_path(arm: Arm) -> Sequence:
    poses = [np.radians(p) for p in PATH_DEG]
    return through(poses, 0.5 * arm.velocity, dwell=0.3)
