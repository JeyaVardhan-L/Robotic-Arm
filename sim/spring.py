"""A rubber band that helps the shoulder, as the tutorial suggests.

The band runs from a post above the shoulder axis to a point on the upper arm,
and is treated as a linear spring that can only pull. Because it is stretched
least when the upper arm is upright, it pushes the arm towards upright from
either side, which is the direction gravity has to be resisted in.

Rubber is neither linear nor stable over time, so this is a first
approximation.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class RubberBand:
    stiffness: float  # N/m
    free_length: float  # m
    post_height: float = 0.05  # m above the shoulder axis (assumed)
    attach: float = 0.06  # m along the upper arm from the shoulder (assumed)

    def length(self, elevation: float) -> float:
        h, a = self.post_height, self.attach
        return float(np.sqrt(h * h + a * a - 2 * h * a * np.sin(elevation)))

    def tension(self, elevation: float) -> float:
        return self.stiffness * max(self.length(elevation) - self.free_length, 0.0)

    def torque(self, elevation: float) -> float:
        """Torque on the shoulder joint, positive towards raising the arm from in front."""
        length = self.length(elevation)
        if length < 1e-9:
            return 0.0
        lever = self.attach * self.post_height * float(np.cos(elevation)) / length
        return self.tension(elevation) * lever
