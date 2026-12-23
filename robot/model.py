"""The robot as links and joints in SI units, derived from the specification and CAD.

This is the structure every exporter (URDF, MJCF, website) reads from.
"""

import math
from dataclasses import dataclass

import numpy as np
from build123d import CenterOf
from numpy.typing import NDArray

from robot.cad import FINGER_BASE, LinkDesign, build_links
from robot.spec import ARM_JOINTS, Spec

Vec3 = tuple[float, float, float]
Matrix = NDArray[np.float64]


@dataclass(frozen=True)
class MassProps:
    mass: float
    com: NDArray[np.float64]
    inertia: Matrix  # about the centre of mass, link axes


@dataclass(frozen=True)
class Joint:
    name: str
    parent: str
    child: str
    origin: Vec3  # from the parent joint frame, at the zero pose
    axis: Vec3
    lower: float
    upper: float
    effort: float
    velocity: float
    kind: str = "revolute"


@dataclass(frozen=True)
class Link:
    design: LinkDesign
    mass_props: MassProps
    box_centre: Vec3  # collision box
    box_size: Vec3

    @property
    def name(self) -> str:
        return self.design.name


@dataclass(frozen=True)
class RobotModel:
    links: tuple[Link, ...]
    joints: tuple[Joint, ...]
    tcp_parent: str
    tcp_origin: Vec3
    home: tuple[float, ...]

    @property
    def total_mass(self) -> float:
        return sum(link.mass_props.mass for link in self.links)


def box_mass_props(mass: float, centre: NDArray[np.float64], size: Vec3) -> MassProps:
    x, y, z = size
    inertia = mass / 12.0 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])
    return MassProps(mass, centre, inertia)


def combine(parts: list[MassProps]) -> MassProps:
    """Mass properties of rigidly joined parts, by the parallel axis theorem."""
    mass = sum(p.mass for p in parts)
    com = sum((p.mass * p.com for p in parts), np.zeros(3)) / mass
    inertia = np.zeros((3, 3))
    for p in parts:
        r = p.com - com
        inertia += p.inertia + p.mass * (r @ r * np.eye(3) - np.outer(r, r))
    return MassProps(mass, com, inertia)


def link_mass_props(design: LinkDesign, spec: Spec) -> MassProps:
    density = spec["printing.effective_density"]
    solid = design.solid.solids()[0]
    centre = solid.center(CenterOf.MASS)
    parts = [
        MassProps(
            density * solid.volume * 1e-9,
            np.array([centre.X, centre.Y, centre.Z]) * 1e-3,
            density * np.array(solid.matrix_of_inertia) * 1e-15,
        )
    ]
    for servo in design.servos:
        size = (servo.size[0] / 1000, servo.size[1] / 1000, servo.size[2] / 1000)
        parts.append(
            box_mass_props(spec[f"servos.{servo.model}.mass"], np.array(servo.centre) / 1000, size)
        )
    return combine(parts)


def _joint_limits(spec: Spec, joint: str) -> tuple[float, float, float, float]:
    lower, upper = spec.limits(joint)
    servo = spec.servo(joint)
    effort = spec[f"servos.{servo}.stall_torque"]
    velocity = (math.pi / 3) / spec[f"servos.{servo}.time_per_60deg"]
    return lower, upper, effort, velocity


def build_model(spec: Spec) -> RobotModel:
    links = []
    for design in build_links(spec):
        if design.collision is None:
            box = design.solid.bounding_box()
            corners = ((box.min.X, box.min.Y, box.min.Z), (box.max.X, box.max.Y, box.max.Z))
        else:
            corners = design.collision
        lo, hi = np.array(corners[0]) / 1000, np.array(corners[1]) / 1000
        cx, cy, cz = ((lo + hi) / 2).tolist()
        sx, sy, sz = (hi - lo).tolist()
        links.append(Link(design, link_mass_props(design, spec), (cx, cy, cz), (sx, sy, sz)))

    g = {k: spec[f"geometry.{k}"] for k in (
        "waist_height", "shoulder_height", "shoulder_offset", "upper_arm",
        "roll_position", "forearm", "tool_length", "jaw_opening",
    )}  # fmt: skip
    chain = [
        ("base", "turret", (0.0, 0.0, g["waist_height"]), (0.0, 0.0, 1.0)),
        ("turret", "upper_arm",
         (g["shoulder_offset"], 0.0, g["shoulder_height"] - g["waist_height"]), (0.0, -1.0, 0.0)),
        ("upper_arm", "forearm", (g["upper_arm"], 0.0, 0.0), (0.0, -1.0, 0.0)),
        ("forearm", "wrist", (g["roll_position"], 0.0, 0.0), (1.0, 0.0, 0.0)),
        ("wrist", "hand", (g["forearm"] - g["roll_position"], 0.0, 0.0), (0.0, -1.0, 0.0)),
    ]  # fmt: skip
    joints = [
        Joint(name, parent, child, origin, axis, *_joint_limits(spec, name))
        for name, (parent, child, origin, axis) in zip(ARM_JOINTS, chain, strict=True)
    ]

    servo = spec.servo("gripper")
    lever = spec["gripper.horn_radius"]
    force = spec[f"servos.{servo}.stall_torque"] / lever
    speed = (math.pi / 3) / spec[f"servos.{servo}.time_per_60deg"] * lever
    for side, name in ((1.0, "finger_left"), (-1.0, "finger_right")):
        joints.append(
            Joint(name, "hand", name, (FINGER_BASE / 1000, 0.0, 0.0), (0.0, side, 0.0),
                  0.0, g["jaw_opening"] / 2, force, speed, "prismatic")
        )  # fmt: skip

    home = tuple(spec[f"joints.{j}.home"] for j in ARM_JOINTS)
    return RobotModel(tuple(links), tuple(joints), "hand", (g["tool_length"], 0.0, 0.0), home)
