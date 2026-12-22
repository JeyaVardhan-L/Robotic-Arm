"""The arm as armkit sees it: five revolute joints and the bodies they carry.

Read from robot/generated/model.json. All joint frames are parallel to the base
frame at the zero pose, so a joint is described by an offset and an axis. The
gripper is treated as part of the hand, with the fingers closed.
"""

import json
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]
MODEL_PATH = Path(__file__).resolve().parents[1] / "robot" / "generated" / "model.json"
DOF = 5
#: Assumed acceleration limit for every joint, rad/s^2. Hobby datasheets give none.
DEFAULT_ACCELERATION = 8.0


@dataclass(frozen=True)
class Body:
    mass: float
    com: Array
    inertia: Array  # about the centre of mass


@dataclass(frozen=True)
class Arm:
    names: tuple[str, ...]
    offsets: Array  # (5, 3) from the previous joint frame (the first from the base)
    axes: Array  # (5, 3)
    tcp: Array  # (3,) from the last joint frame
    lower: Array
    upper: Array
    effort: Array  # stall torque of each joint's servo, N m
    velocity: Array  # no-load speed, rad/s
    home: Array
    bodies: tuple[Body, ...]  # bodies[i] moves with joint i

    def within_limits(self, q: Array, tolerance: float = 1e-9) -> bool:
        return bool(np.all(q >= self.lower - tolerance) and np.all(q <= self.upper + tolerance))

    def with_payload(self, mass: float) -> "Arm":
        """The same arm holding a point mass at the grasp point."""
        payload = Body(mass, self.tcp, np.zeros((3, 3)))
        return replace(self, bodies=(*self.bodies[:-1], join(self.bodies[-1], payload)))


def join(a: Body, b: Body) -> Body:
    """Two rigidly joined bodies, by the parallel axis theorem."""
    mass = a.mass + b.mass
    com = (a.mass * a.com + b.mass * b.com) / mass
    inertia = np.zeros((3, 3))
    for body in (a, b):
        r = body.com - com
        inertia += body.inertia + body.mass * (r @ r * np.eye(3) - np.outer(r, r))
    return Body(mass, com, inertia)


def load_arm(path: Path = MODEL_PATH) -> Arm:
    data: dict[str, Any] = json.loads(path.read_text())
    links = {link["name"]: link for link in data["links"]}
    joints = data["joints"]
    arm_joints = [j for j in joints if j["type"] == "revolute"]

    def body(name: str, shift: Array) -> Body:
        link = links[name]
        return Body(link["mass"], np.array(link["com"]) + shift, np.array(link["inertia"]))

    bodies = [body(j["child"], np.zeros(3)) for j in arm_joints]
    for finger in (j for j in joints if j["type"] == "prismatic"):
        bodies[-1] = join(bodies[-1], body(finger["child"], np.array(finger["origin"])))

    def column(key: str) -> Array:
        return np.array([j[key] for j in arm_joints], dtype=np.float64)

    return Arm(
        names=tuple(j["name"] for j in arm_joints),
        offsets=column("origin"),
        axes=column("axis"),
        tcp=np.array(data["tcp"]["origin"]),
        lower=column("lower"),
        upper=column("upper"),
        effort=column("effort"),
        velocity=column("velocity"),
        home=np.array(data["home"]),
        bodies=tuple(bodies),
    )
