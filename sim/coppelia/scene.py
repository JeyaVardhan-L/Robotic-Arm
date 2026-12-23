"""Build the arm, floor and objects in CoppeliaSim from the generated URDF.

Each link is its collision box, given the URDF's mass and inertia, with the
generated meshes attached for looks. The arm does not collide with itself, as in
the other simulators.
"""

import struct
from pathlib import Path
from typing import Any

import numpy as np

from sim.base import Array, Scene
from sim.urdf import URDF, ArmDescription, LinkData

#: Links that can touch the floor and objects.
TOUCHING = ("forearm", "wrist", "hand", "finger_left", "finger_right")
#: Collide with other object trees only, never within the same one.
MASK_OTHERS = 0xFF00
MESHES = URDF.parent / "meshes"


def _pose(position: Array) -> list[float]:
    return [float(position[0]), float(position[1]), float(position[2]), 0.0, 0.0, 0.0, 1.0]


def _quat_from_z(axis: Array) -> list[float]:
    """Quaternion (x, y, z, w) turning +z onto `axis`."""
    z = np.array([0.0, 0.0, 1.0])
    a = axis / np.linalg.norm(axis)
    w = 1.0 + float(z @ a)
    if w < 1e-9:
        return [1.0, 0.0, 0.0, 0.0]
    q = np.array([*np.cross(z, a), w])
    return [float(v) for v in q / np.linalg.norm(q)]


def _set_mass(sim: Any, shape: int, mass: float, com: Array, inertia: Array) -> None:
    """Mass and inertia about the centre of mass, `com` given in the shape's frame."""
    sim.setShapeMass(shape, float(mass))
    matrix = [1, 0, 0, com[0], 0, 1, 0, com[1], 0, 0, 1, com[2]]
    sim.setShapeInertia(shape, [float(v) for v in inertia.ravel()], [float(v) for v in matrix])


def _dynamics(sim: Any, shape: int, *, static: bool, respondable: bool, friction: float) -> None:
    sim.setObjectInt32Param(shape, sim.shapeintparam_static, int(static))
    sim.setObjectInt32Param(shape, sim.shapeintparam_respondable, int(respondable))
    sim.setEngineFloatParam(sim.bullet_body_oldfriction, shape, friction)
    sim.setEngineFloatParam(sim.ode_body_friction, shape, friction)


def _mesh(
    sim: Any, path: Path, parent: int, origin: Array, colour: tuple[float, float, float]
) -> None:
    data = path.read_bytes()
    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", 9), ("attr", "<u2")])
    count = struct.unpack("<I", data[80:84])[0]
    vertices = np.frombuffer(data, record, count=count, offset=84)["vertices"]
    shape = sim.createShape(0, 0.5, [float(v) for v in vertices.ravel()], list(range(count * 3)))
    sim.setShapeColor(shape, None, sim.colorcomponent_ambient_diffuse, colour)
    sim.setObjectParent(shape, parent, False)
    sim.setObjectPose(shape, _pose(origin), parent)
    _dynamics(sim, shape, static=True, respondable=False, friction=0.0)


def _link_shape(sim: Any, link: LinkData, origin: Array, parent: int, visuals: bool) -> int:
    """The link's box, placed so that the link frame is at `origin` in the world."""
    shape = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [float(v) for v in link.box_size])
    sim.setObjectAlias(shape, link.name)
    sim.setObjectPose(shape, _pose(origin + link.box_centre), sim.handle_world)
    if parent >= 0:
        sim.setObjectParent(shape, parent, True)
    _set_mass(sim, shape, link.mass, link.com - link.box_centre, link.inertia)
    _dynamics(
        sim, shape,
        static=link.name == "base", respondable=link.name in TOUCHING, friction=1.0,
    )  # fmt: skip
    sim.setObjectInt32Param(shape, sim.shapeintparam_respondable_mask, MASK_OTHERS)
    if visuals:
        sim.setObjectInt32Param(shape, sim.objintparam_visibility_layer, 256)  # hidden
        for name, colour in link.visuals:
            _mesh(sim, MESHES / name, shape, -link.box_centre, colour)
    return int(shape)


def build(sim: Any, arm: ArmDescription, scene: Scene, visuals: bool = False) -> dict[str, Any]:
    """Create everything and return the handles the adapter needs."""
    handles: dict[str, Any] = {"joints": {}, "links": {}, "objects": []}
    origins = {"base": np.zeros(3)}
    handles["links"]["base"] = _link_shape(sim, arm.links["base"], origins["base"], -1, visuals)
    for joint in arm.joints:
        origin = origins[joint.parent] + joint.origin
        origins[joint.child] = origin
        revolute = joint.kind == "revolute"
        handle = sim.createJoint(
            sim.joint_revolute if revolute else sim.joint_prismatic, sim.jointmode_dynamic, 0,
            [0.02, 0.005],
        )  # fmt: skip
        sim.setObjectAlias(handle, joint.name)
        # Without this a new joint has CoppeliaSim's default range, not the arm's.
        sim.setJointInterval(handle, False, [joint.lower, joint.upper - joint.lower])
        sim.setObjectPose(
            handle, [*map(float, origin), *_quat_from_z(joint.axis)], sim.handle_world
        )
        sim.setObjectParent(handle, handles["links"][joint.parent], True)
        sim.setObjectInt32Param(handle, sim.jointintparam_dynctrlmode, sim.jointdynctrl_force)
        sim.setJointTargetForce(handle, 0.0)
        handles["joints"][joint.name] = handle
        child = _link_shape(sim, arm.links[joint.child], origin, handle, visuals)
        handles["links"][joint.child] = child

    if scene.floor:
        floor = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [2.0, 2.0, 0.1])
        sim.setObjectAlias(floor, "floor")
        sim.setObjectPose(floor, [0, 0, -0.05, 0, 0, 0, 1], sim.handle_world)
        _dynamics(sim, floor, static=True, respondable=True, friction=1.0)
        if visuals:  # the new scene already draws a floor at the same height
            sim.setObjectInt32Param(floor, sim.objintparam_visibility_layer, 256)
        handles["floor"] = floor

    for i, obj in enumerate(scene.objects):
        shape = sim.createPrimitiveShape(
            sim.primitiveshape_cylinder, [2 * obj.radius, 2 * obj.radius, obj.height]
        )
        sim.setObjectAlias(shape, f"object{i}")
        sim.setObjectPose(
            shape, [obj.x, obj.y, obj.height / 2 + obj.drop, 0, 0, 0, 1], sim.handle_world
        )
        across = obj.mass * (3 * obj.radius**2 + obj.height**2) / 12
        inertia = np.diag([across, across, obj.mass * obj.radius**2 / 2])
        _set_mass(sim, shape, obj.mass, np.zeros(3), inertia)
        _dynamics(sim, shape, static=False, respondable=True, friction=obj.friction)
        sim.setShapeColor(shape, None, sim.colorcomponent_ambient_diffuse, [0.75, 0.25, 0.07])
        handles["objects"].append(shape)
    return handles
