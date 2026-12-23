"""CoppeliaSim implementation of the simulator interface.

CoppeliaSim must already be running with its ZMQ remote API (see
`labs/benchmark_suite.py`). The simulation is stepped from here, one physics step
per call. CoppeliaSim Edu cannot run headless.
"""

import os
from typing import Any

import numpy as np

from robot.spec import ARM_JOINTS
from sim.base import FINGER_DAMPING, Array, Scene
from sim.coppelia.scene import build
from sim.urdf import load, with_armature, with_payload

PORT = int(os.environ.get("COPPELIASIM_PORT", "23055"))
FINGERS = ("finger_left_joint", "finger_right_joint")
ENGINES = ("bullet", "ode")


def connect(port: int = PORT, timeout_s: float = 60.0) -> Any:
    """A client that raises instead of waiting forever if CoppeliaSim dies."""
    import zmq
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient

    client = RemoteAPIClient(port=port)
    client.socket.setsockopt(zmq.RCVTIMEO, int(timeout_s * 1000))
    # Otherwise closing the client waits forever to deliver a request to a dead server.
    client.socket.setsockopt(zmq.LINGER, 0)
    return client


class CoppeliaSimulator:
    def __init__(
        self,
        scene: Scene | None = None,
        *,
        engine: str = "bullet",
        port: int = PORT,
        visuals: bool = True,
        display: bool = False,
        client: Any = None,
    ) -> None:
        if client is None:
            client = connect(port)
        self.scene = scene or Scene()
        self.engine = engine
        self._sim = sim = client.require("sim")
        self._stop()
        sim.closeScene()  # leaves a fresh, empty-but-for-defaults scene
        sim.setInt32Param(sim.intparam_dynamic_engine, getattr(sim, f"physics_{engine}"))
        if engine == "bullet":
            # The default, Bullet 2.78, lets the fingers squeeze straight through
            # a 28 g object; 2.83 holds it with the same settings.
            sim.setIntProperty(sim.handle_scene, "dynamics.engineVersion", 283)
        sim.setFloatParam(sim.floatparam_simulation_time_step, self.scene.timestep)
        sim.setFloatParam(sim.floatparam_physicstimestep, self.scene.timestep)
        sim.setBoolParam(sim.boolparam_display_enabled, display)

        self._arm = with_payload(with_armature(load(), self.scene.armature), self.scene.payload)
        handles = build(sim, self._arm, self.scene, visuals)
        self._joints = [handles["joints"][f"{n}_joint"] for n in ARM_JOINTS]
        self._fingers = [handles["joints"][n] for n in FINGERS]
        self._hand = handles["links"]["hand"]
        self._objects = handles["objects"]
        hand = self._arm.links["hand"]
        self._tcp_in_hand = self._arm.tcp - hand.box_centre
        self._steps = 0
        self.reset(np.zeros(len(ARM_JOINTS)))

    def _stop(self) -> None:
        sim = self._sim
        if sim.getSimulationState() != sim.simulation_stopped:
            sim.stopSimulation()
            while sim.getSimulationState() != sim.simulation_stopped:
                pass

    def close(self) -> None:
        self._stop()

    @property
    def time(self) -> float:
        return self._steps * self.scene.timestep

    def reset(self, q: Array, opening: float | None = None) -> None:
        """Put the arm at `q`. Stopping the simulation restores everything else."""
        sim = self._sim
        self._stop()
        upper = self._arm.joints[-1].upper
        half = upper if opening is None else opening / 2
        for handle, value in zip(self._joints + self._fingers, [*q, half, half], strict=True):
            sim.setJointPosition(handle, float(value))
        sim.setStepping(True)
        sim.startSimulation()
        self._steps = 0

    def positions(self) -> Array:
        return np.array([self._sim.getJointPosition(j) for j in self._joints])

    def velocities(self) -> Array:
        return np.array([self._sim.getJointVelocity(j) for j in self._joints])

    def step(self, torque: Array, grip_force: float = 0.0) -> None:
        for joint, value in zip(self._joints, torque, strict=True):
            self._sim.setJointTargetForce(joint, float(value))
        for finger in self._fingers:
            drag = FINGER_DAMPING * self._sim.getJointVelocity(finger)
            self._sim.setJointTargetForce(finger, float(-grip_force - drag))
        self._sim.step()
        self._steps += 1

    def tool_position(self) -> Array:
        m = np.array(self._sim.getObjectMatrix(self._hand, self._sim.handle_world)).reshape(3, 4)
        return np.asarray(m[:, :3] @ self._tcp_in_hand + m[:, 3])

    def finger_opening(self) -> float:
        return float(sum(self._sim.getJointPosition(j) for j in self._fingers))

    def object_pose(self, index: int = 0) -> tuple[Array, Array]:
        handle = self._objects[index]
        m = np.array(self._sim.getObjectMatrix(handle, self._sim.handle_world)).reshape(3, 4)
        return np.array(m[:, 3]), np.array(m[:, 2])
