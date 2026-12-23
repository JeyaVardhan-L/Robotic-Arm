"""MuJoCo implementation of the simulator interface.

The arm comes from the generated MJCF. This adds motors, the floor, objects and
payload. The hand, fingers, wrist and forearm can touch the floor and objects;
the arm does not collide with itself.
"""

import mujoco
import numpy as np

from robot.generate import OUT
from robot.spec import ARM_JOINTS
from sim.base import Array, Scene

FINGERS = ("finger_left_joint", "finger_right_joint")
TOUCHING = ("forearm", "wrist", "hand", "finger_left", "finger_right")


def _build(scene: Scene) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(OUT / "arm.xml"))
    spec.option.timestep = scene.timestep
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10

    for geom in spec.geoms:
        if geom.name.endswith("_collision"):
            touching = geom.name.removesuffix("_collision") in TOUCHING
            geom.contype, geom.conaffinity = (1, 0) if touching else (0, 0)
    # A plain backdrop for rendering; it has no effect on the physics.
    spec.add_texture(
        name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[0.97, 0.97, 0.97],
        rgb2=[0.97, 0.97, 0.97], width=8, height=8,
    )  # fmt: skip
    if scene.floor:
        spec.worldbody.add_geom(
            name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.1],
            contype=2, conaffinity=3, rgba=[0.85, 0.85, 0.85, 1],
        )  # fmt: skip

    for name, armature in zip(ARM_JOINTS, scene.armature, strict=True):
        spec.joint(f"{name}_joint").armature = armature
        motor = spec.add_actuator(name=name, target=f"{name}_joint")
        motor.trntype = mujoco.mjtTrn.mjTRN_JOINT
    for name in FINGERS:
        joint = spec.joint(name)
        joint.armature, joint.damping = 0.01, np.array([2.0, 0.0, 0.0])
    grip = spec.add_actuator(name="grip", target=FINGERS[0])
    grip.trntype = mujoco.mjtTrn.mjTRN_JOINT

    for i, obj in enumerate(scene.objects):
        body = spec.worldbody.add_body(name=f"object{i}", pos=[obj.x, obj.y, obj.height / 2])
        body.add_freejoint(name=f"object{i}_joint")
        body.add_geom(
            type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[obj.radius, obj.height / 2, 0],
            mass=obj.mass, friction=[obj.friction, 0.005, 0.0001], condim=4,
            contype=2, conaffinity=3, priority=1, rgba=[0.23, 0.65, 0.53, 1],
        )  # fmt: skip

    if scene.payload > 0:
        hand = spec.body("hand")
        tcp = spec.site("tcp").pos
        load = hand.add_body(name="payload", pos=tcp)
        load.mass = scene.payload
        load.ipos = [0, 0, 0]
        load.inertia = [1e-9, 1e-9, 1e-9]
        load.explicitinertial = True
    return spec.compile()


class MujocoSimulator:
    def __init__(self, scene: Scene | None = None) -> None:
        self.scene = scene or Scene()
        self.model = _build(self.scene)
        self.data = mujoco.MjData(self.model)
        joints = [self.model.joint(f"{name}_joint") for name in ARM_JOINTS]
        self._qpos = np.array([j.qposadr[0] for j in joints])
        self._dof = np.array([j.dofadr[0] for j in joints])
        self._fingers = np.array([self.model.joint(n).qposadr[0] for n in FINGERS])
        self._tcp = self.model.site("tcp").id
        self.reset(np.zeros(len(ARM_JOINTS)))

    @property
    def time(self) -> float:
        return float(self.data.time)

    def reset(self, q: Array, opening: float | None = None) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self._qpos] = q
        limit = self.model.joint(FINGERS[0]).range[1]
        self.data.qpos[self._fingers] = limit if opening is None else opening / 2
        mujoco.mj_forward(self.model, self.data)

    def positions(self) -> Array:
        return np.array(self.data.qpos[self._qpos])

    def velocities(self) -> Array:
        return np.array(self.data.qvel[self._dof])

    def step(self, torque: Array, grip_force: float = 0.0) -> None:
        self.data.ctrl[: len(ARM_JOINTS)] = torque
        self.data.ctrl[len(ARM_JOINTS)] = -grip_force
        mujoco.mj_step(self.model, self.data)

    def tool_position(self) -> Array:
        mujoco.mj_kinematics(self.model, self.data)
        return np.array(self.data.site_xpos[self._tcp])

    def finger_opening(self) -> float:
        return float(self.data.qpos[self._fingers].sum())

    def object_pose(self, index: int = 0) -> tuple[Array, Array]:
        body = self.data.body(f"object{index}")
        return np.array(body.xpos), np.array(body.xmat[[2, 5, 8]])
