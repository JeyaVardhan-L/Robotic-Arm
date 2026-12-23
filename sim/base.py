"""What every simulator adapter provides.

The interface is deliberately low level: joint torques in, joint state out.
Servos and controllers are ordinary code on top of it, so the same ones can be
run against every engine.
"""

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]


#: Friction in the finger slides, N s/m. Without it the free fingers wander.
FINGER_DAMPING = 2.0


@dataclass(frozen=True)
class Cylinder:
    """An upright cylinder standing on the floor, to be picked up."""

    x: float
    y: float
    radius: float = 0.010
    height: float = 0.050
    mass: float = 0.020
    friction: float = 1.0
    drop: float = 0.0  # starts this far above the floor


@dataclass(frozen=True)
class Scene:
    timestep: float = 0.001
    payload: float = 0.0  # point mass fixed at the grasp point, kg
    floor: bool = True
    objects: tuple[Cylinder, ...] = field(default_factory=tuple)
    armature: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)  # reflected rotor inertia, kg m^2
    #: Fold the armature into the link inertias, as engines without it have to.
    lumped_armature: bool = False


class Simulator(Protocol):
    scene: Scene

    @property
    def time(self) -> float: ...

    def reset(self, q: Array) -> None:
        """Put the arm at rest at `q` and the objects back where they started."""

    def positions(self) -> Array:
        """The five arm joint angles, rad."""

    def velocities(self) -> Array: ...

    def step(self, torque: Array, grip_force: float = 0.0) -> None:
        """Advance one timestep. Positive grip force closes the fingers."""

    def tool_position(self) -> Array: ...

    def finger_opening(self) -> float:
        """Gap between the fingers, m."""

    def object_pose(self, index: int = 0) -> tuple[Array, Array]:
        """Position of an object's centre and its upward axis."""
