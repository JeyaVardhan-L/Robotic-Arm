"""Run the pick-and-place state machine on the arm in Gazebo.

Free moves are planned by MoveIt to joint goals; the short vertical moves are
straight lines computed here and sent to the trajectory controller. The object's
pose comes from the simulator, which stands in for a camera.
"""

import json
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_app.motion import joints_for, straight
from arm_app.task import OBJECT_M, Point, Report, Seen, State, pick_and_place
from armkit.model import load_arm

ARM = [f"{n}_joint" for n in ("waist", "shoulder", "elbow", "wrist_roll", "wrist_pitch")]
FINGERS = ["finger_left_joint", "finger_right_joint"]
OBJECT_HEIGHT = 0.050
RECORD_FPS = 30


def seconds(t: float) -> Duration:
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


class PickAndPlace(Node):
    def __init__(self) -> None:
        super().__init__("pick_and_place")
        self.declare_parameter("place_x", 0.09)
        self.declare_parameter("place_y", 0.11)
        # Error added to the first reading of the object, to show recovery.
        self.declare_parameter("fault_offset_m", 0.0)
        self.declare_parameter("record", "")
        self.arm = load_arm()
        self.q: np.ndarray | None = None
        self.fingers = 0.04
        self.object: Pose | None = None
        self.detections = 0
        self.samples: dict[str, list[Any]] = {"q": [], "opening": [], "object": []}
        self._next_sample = 0.0

        self.create_subscription(JointState, "joint_states", self._on_joints, 50)
        self.create_subscription(Pose, "/model/cylinder/pose", self._on_object, 20)
        self.move_group = ActionClient(self, MoveGroup, "move_action")
        self.arm_action = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self.gripper_action = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )
        self.scene = self.create_client(ApplyPlanningScene, "apply_planning_scene")

    # --- state from the simulator -------------------------------------------------

    def _on_joints(self, msg: JointState) -> None:
        position = dict(zip(msg.name, msg.position, strict=False))
        if not all(n in position for n in ARM + FINGERS):
            return
        self.q = np.array([position[n] for n in ARM])
        self.fingers = sum(position[n] for n in FINGERS)
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.object is None or now < self._next_sample:
            return
        self._next_sample = max(self._next_sample + 1 / RECORD_FPS, now)
        p, o = self.object.position, self.object.orientation
        up = (2 * (o.x * o.z + o.w * o.y), 2 * (o.y * o.z - o.w * o.x), self._upright(o))
        self.samples["q"].append([round(float(v), 4) for v in self.q])
        self.samples["opening"].append(round(float(self.fingers), 4))
        self.samples["object"].append([round(float(v), 4) for v in (p.x, p.y, p.z, *up)])

    def _on_object(self, msg: Pose) -> None:
        self.object = msg

    @staticmethod
    def _upright(o: Any) -> float:
        return float(1 - 2 * (o.x * o.x + o.y * o.y))

    # --- the Robot interface of arm_app.task -------------------------------------

    def detect(self) -> Seen | None:
        self.pause(0.2)
        if self.object is None:
            return None
        p = self.object.position
        self.detections += 1
        offset = self.get_parameter("fault_offset_m").value if self.detections == 1 else 0.0
        return Seen((p.x + offset, p.y, p.z), self._upright(self.object.orientation))

    def move_free(self, point: Point) -> bool:
        assert self.q is not None
        goal = joints_for(self.arm, point, self.q)
        return goal is not None and self._plan_to(goal)

    def move_straight(self, start: Point, end: Point) -> bool:
        assert self.q is not None
        self._remove_object()
        path = straight(self.arm, start, end, self.q)
        if path is None:
            return False
        duration = 1.0
        times = [duration * (i + 1) / len(path) for i in range(len(path))]
        return self._follow(self.arm_action, ARM, path, times)

    def grip(self, gap: float) -> float:
        half = gap / 2
        self._follow(self.gripper_action, FINGERS, [np.array([half, half])], [0.4])
        self.pause(0.3)
        return float(self.fingers)

    def go_home(self) -> bool:
        return self._plan_to(self.arm.home)

    # --- ROS plumbing ------------------------------------------------------------

    def pause(self, duration: float) -> None:
        """Wait in simulated time."""
        end = self.get_clock().now().nanoseconds + int(duration * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            time.sleep(0.005)

    def _wait(self, future: Any, timeout: float = 60.0) -> Any:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done():
            if time.monotonic() > deadline:
                return None
            time.sleep(0.005)
        return future.result()

    def _run_action(self, client: Any, goal: Any) -> Any:
        handle = self._wait(client.send_goal_async(goal))
        if handle is None or not handle.accepted:
            return None
        done = self._wait(handle.get_result_async())
        return None if done is None else done.result

    def _follow(
        self, client: Any, joints: list[str], path: list[np.ndarray], times: list[float]
    ) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=seconds(t))
            for q, t in zip(path, times, strict=True)
        ]
        result = self._run_action(client, goal)
        return result is not None and result.error_code == 0

    def _plan_to(self, q: np.ndarray) -> bool:
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = "arm"
        request.num_planning_attempts = 4
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        request.goal_constraints = [
            Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=name, position=float(v),
                        tolerance_above=0.001, tolerance_below=0.001, weight=1.0,
                    )
                    for name, v in zip(ARM, q, strict=True)
                ]
            )
        ]  # fmt: skip
        self._add_object()
        result = self._run_action(self.move_group, goal)
        return result is not None and result.error_code.val == 1

    def _collision(self, name: str, shape: int, size: list[float], pose: Pose) -> CollisionObject:
        item = CollisionObject(id=name, operation=CollisionObject.ADD)
        item.header.frame_id = "world"
        item.primitives = [SolidPrimitive(type=shape, dimensions=size)]
        item.primitive_poses = [pose]
        return item

    def _apply(self, *objects: CollisionObject) -> None:
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = list(objects)
        self._wait(self.scene.call_async(ApplyPlanningScene.Request(scene=scene)), 10.0)

    def _add_floor(self) -> None:
        pose = Pose()
        pose.position.z = -0.011
        self._apply(self._collision("floor", SolidPrimitive.BOX, [1.0, 1.0, 0.02], pose))

    def _add_object(self) -> None:
        """Tell the planner about the object, unless the fingers are around it."""
        if self.object is None or self.fingers < 0.03:
            self._remove_object()
            return
        size = [OBJECT_HEIGHT, OBJECT_M / 2]
        self._apply(self._collision("object", SolidPrimitive.CYLINDER, size, self.object))

    def _remove_object(self) -> None:
        item = CollisionObject(id="object", operation=CollisionObject.REMOVE)
        item.header.frame_id = "world"
        self._apply(item)

    def ready(self) -> bool:
        servers = (self.move_group, self.arm_action, self.gripper_action)
        if not all(c.wait_for_server(timeout_sec=60.0) for c in servers):
            return False
        if not self.scene.wait_for_service(timeout_sec=60.0):
            return False
        deadline = time.monotonic() + 60.0
        while (self.q is None or self.object is None) and time.monotonic() < deadline:
            time.sleep(0.05)
        return self.q is not None and self.object is not None

    def run(self) -> Report:
        self._add_floor()
        self.pause(1.0)
        place = (self.get_parameter("place_x").value, self.get_parameter("place_y").value)

        def log(state: State, note: str) -> None:
            self.get_logger().info(f"state {state.value} {note}".rstrip())

        report = pick_and_place(self, place, on_state=log)
        self.pause(0.5)
        return report


def main() -> None:
    rclpy.init()
    node = PickAndPlace()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    report = node.run() if node.ready() else Report(reason="the simulation did not start")
    result = {
        "success": report.success,
        "attempts": report.attempts,
        "place_error_m": report.place_error_m,
        "reason": report.reason,
        "events": report.events,
    }
    node.get_logger().info("result " + json.dumps(result))
    record = node.get_parameter("record").value
    if record:
        place = [node.get_parameter("place_x").value, node.get_parameter("place_y").value]
        data = {"fps": RECORD_FPS, "place": place, **result, **node.samples}
        Path(record).write_text(json.dumps(data, separators=(",", ":")) + "\n")
    executor.shutdown()
    rclpy.try_shutdown()
    sys.exit(0 if report.success else 1)
