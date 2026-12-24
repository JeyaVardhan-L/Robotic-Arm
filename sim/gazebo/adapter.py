"""Gazebo (DART) implementation of the simulator interface.

The world is written as SDF from the generated URDF and stepped in this process
with gz-sim's `TestFixture`, one physics step per call. It needs the system
Python that ROS uses, with /opt/ros/lyrical sourced; it does not use ROS itself.
"""

import itertools
import tempfile
from pathlib import Path
from typing import Any

import numpy as np
from gz.math import Pose3d
from gz.sim import Joint, Link, Model, TestFixture, World, world_entity

from robot.spec import ARM_JOINTS
from sim.base import FINGER_DAMPING, Array, Scene
from sim.urdf import (
    ArmDescription,
    LinkData,
    load,
    with_armature,
    with_payload,
)

FINGERS = ("finger_left_joint", "finger_right_joint")
TOUCHING = ("forearm", "wrist", "hand", "finger_left", "finger_right")
#: Collision bitmasks: the arm never touches itself.
ARM_MASK, WORLD_MASK = 0x01, 0x03


def _v(values: Any) -> str:
    return " ".join(f"{float(v):.9g}" for v in values)


def _inertial(mass: float, com: Array, i: Array) -> str:
    return (
        f"<inertial><pose>{_v(com)} 0 0 0</pose><mass>{mass:.9g}</mass><inertia>"
        f"<ixx>{i[0, 0]:.9g}</ixx><iyy>{i[1, 1]:.9g}</iyy><izz>{i[2, 2]:.9g}</izz>"
        f"<ixy>{i[0, 1]:.9g}</ixy><ixz>{i[0, 2]:.9g}</ixz><iyz>{i[1, 2]:.9g}</iyz>"
        "</inertia></inertial>"
    )


def _collision(shape: str, friction: float, mask: int, pose: str = "0 0 0 0 0 0") -> str:
    return (
        f"<collision name='c'><pose>{pose}</pose><geometry>{shape}</geometry><surface>"
        f"<friction><ode><mu>{friction}</mu><mu2>{friction}</mu2></ode></friction>"
        f"<contact><collide_bitmask>{mask}</collide_bitmask></contact></surface></collision>"
    )


def _link(link: LinkData, origin: Array) -> str:
    collision = ""
    if link.name in TOUCHING:
        box = f"<box><size>{_v(link.box_size)}</size></box>"
        collision = _collision(box, 1.0, ARM_MASK, f"{_v(link.box_centre)} 0 0 0")
    return (
        f"<link name='{link.name}'><pose>{_v(origin)} 0 0 0</pose>"
        f"{_inertial(link.mass, link.com, link.inertia)}{collision}</link>"
    )


def world_sdf(arm: ArmDescription, scene: Scene, name: str = "bench") -> str:
    origins = {"base": np.zeros(3)}
    links = [_link(arm.links["base"], origins["base"])]
    joints = ["<joint name='fixed' type='fixed'><parent>world</parent><child>base</child></joint>"]
    for joint in arm.joints:
        origins[joint.child] = origins[joint.parent] + joint.origin
        links.append(_link(arm.links[joint.child], origins[joint.child]))
        finger = joint.kind == "prismatic"
        # DART leaves a finger stuck once it touches its limit, so give it a
        # millimetre more travel than the lab ever asks for.
        upper = joint.upper + 0.001 if finger else joint.upper
        damping = f"<dynamics><damping>{FINGER_DAMPING}</damping></dynamics>" if finger else ""
        joints.append(
            f"<joint name='{joint.name}' type='{joint.kind}'><parent>{joint.parent}</parent>"
            f"<child>{joint.child}</child><axis><xyz>{_v(joint.axis)}</xyz><limit>"
            f"<lower>{joint.lower:.9g}</lower><upper>{upper:.9g}</upper>"
            f"</limit>{damping}</axis></joint>"
        )
    models = [f"<model name='arm'>{''.join(links)}{''.join(joints)}</model>"]
    if scene.floor:
        plane = "<plane><normal>0 0 1</normal><size>2 2</size></plane>"
        models.append(
            "<model name='floor'><static>true</static><link name='link'>"
            f"{_collision(plane, 1.0, WORLD_MASK)}</link></model>"
        )
    for i, obj in enumerate(scene.objects):
        across = obj.mass * (3 * obj.radius**2 + obj.height**2) / 12
        inertia = np.diag([across, across, obj.mass * obj.radius**2 / 2])
        shape = f"<cylinder><radius>{obj.radius}</radius><length>{obj.height}</length></cylinder>"
        z = obj.height / 2 + obj.drop
        models.append(
            f"<model name='object{i}'><pose>{obj.x} {obj.y} {z} 0 0 0</pose>"
            f"<link name='link'>{_inertial(obj.mass, np.zeros(3), inertia)}"
            f"{_collision(shape, obj.friction, WORLD_MASK)}</link></model>"
        )
    return (
        f"<?xml version='1.0'?><sdf version='1.9'><world name='{name}'>"
        f"<physics name='p' type='dart'><max_step_size>{scene.timestep}</max_step_size>"
        "<real_time_factor>0</real_time_factor></physics>"
        "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>"
        f"{''.join(models)}</world></sdf>"
    )


#: Worlds alive in one process need different names.
_WORLDS = itertools.count()


class GazeboSimulator:
    def __init__(self, scene: Scene | None = None) -> None:
        self.scene = scene or Scene()
        self._arm = with_payload(with_armature(load(), self.scene.armature), self.scene.payload)
        self._folder = tempfile.TemporaryDirectory()
        self._world = Path(self._folder.name) / "bench.sdf"
        self._fixture: Any = None
        self._server: Any = None
        self._bound = False
        self._start: Array | None = None
        self._q: Array = np.zeros(len(ARM_JOINTS) + len(FINGERS))
        self._qd: Array = np.zeros_like(self._q)
        self._forces: Array = np.zeros_like(self._q)
        self._steps = 0
        self.reset(np.zeros(len(ARM_JOINTS)))

    # --- callbacks inside the Gazebo update loop ----------------------------------

    def _bind(self, ecm: Any) -> None:
        world = World(world_entity(ecm))
        arm = Model(world.model_by_name(ecm, "arm"))
        names = [f"{n}_joint" for n in ARM_JOINTS] + list(FINGERS)
        self._joints = [Joint(arm.joint_by_name(ecm, n)) for n in names]
        for joint in self._joints:
            joint.enable_position_check(ecm, True)
            joint.enable_velocity_check(ecm, True)
        self._hand = Link(arm.link_by_name(ecm, "hand"))
        self._objects = [
            Link(Model(world.model_by_name(ecm, f"object{i}")).link_by_name(ecm, "link"))
            for i in range(len(self.scene.objects))
        ]
        self._bound = True

    def _pre_update(self, _info: Any, ecm: Any) -> None:
        if not self._bound:
            self._bind(ecm)
        if self._start is not None:
            for joint, value in zip(self._joints, self._start, strict=True):
                joint.reset_position(ecm, [float(value)])
                joint.reset_velocity(ecm, [0.0])
            self._start = None
        for joint, value in zip(self._joints, self._forces, strict=True):
            joint.set_force(ecm, [float(value)])

    def _post_update(self, _info: Any, ecm: Any) -> None:
        q = [joint.position(ecm) for joint in self._joints]
        qd = [joint.velocity(ecm) for joint in self._joints]
        if all(q):
            self._q = np.array([v[0] for v in q])
            self._qd = np.array([v[0] if v else 0.0 for v in qd])
        hand = self._hand.world_pose(ecm)
        if hand is not None:
            self._hand_pose = hand
        self._object_poses = [link.world_pose(ecm) for link in self._objects]

    # --- the Simulator interface --------------------------------------------------

    @property
    def time(self) -> float:
        return self._steps * self.scene.timestep

    def reset(self, q: Array, opening: float | None = None) -> None:
        """Start a fresh world with the arm at `q`."""
        upper = self._arm.joints[-1].upper
        half = upper if opening is None else opening / 2
        self.close(keep_files=True)
        self._start = np.array([*q, half, half], dtype=np.float64)
        self._q = self._start.copy()
        self._qd = np.zeros_like(self._q)
        self._forces = np.zeros_like(self._q)
        self._steps = 0
        self._bound = False
        sdf = world_sdf(self._arm, self.scene, f"bench{next(_WORLDS)}")
        self._world.write_text(sdf)
        self._fixture = TestFixture(str(self._world))
        self._fixture.on_pre_update(self._pre_update)
        self._fixture.on_post_update(self._post_update)
        self._fixture.finalize()
        self._server = self._fixture.server()
        # One step puts the arm at its start and fills in the state.
        self._server.run(True, 1, False)
        if not self._bound:
            raise RuntimeError("Gazebo did not load the world; see its messages above")

    def close(self, keep_files: bool = False) -> None:
        self._server = None
        self._fixture = None
        if not keep_files:
            self._folder.cleanup()

    def positions(self) -> Array:
        return np.array(self._q[: len(ARM_JOINTS)])

    def velocities(self) -> Array:
        return np.array(self._qd[: len(ARM_JOINTS)])

    def step(self, torque: Array, grip_force: float = 0.0) -> None:
        self._forces = np.array([*torque, -grip_force, -grip_force])
        self._server.run(True, 1, False)
        self._steps += 1

    def tool_position(self) -> Array:
        return self._apply(self._hand_pose, self._arm.tcp)

    def finger_opening(self) -> float:
        return float(self._q[len(ARM_JOINTS) :].sum())

    @staticmethod
    def _apply(pose: Pose3d, point: Array) -> Array:
        offset = pose.rot().rotate_vector(_vector(point))
        p = pose.pos()
        return np.array([p.x() + offset.x(), p.y() + offset.y(), p.z() + offset.z()])

    def object_pose(self, index: int = 0) -> tuple[Array, Array]:
        pose = self._object_poses[index]
        p = pose.pos()
        up = pose.rot().rotate_vector(_vector(np.array([0.0, 0.0, 1.0])))
        return np.array([p.x(), p.y(), p.z()]), np.array([up.x(), up.y(), up.z()])


def _vector(v: Array) -> Any:
    from gz.math import Vector3d

    return Vector3d(float(v[0]), float(v[1]), float(v[2]))
