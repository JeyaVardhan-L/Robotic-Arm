"""Headless: the controllers come up and a trajectory ends where it was told to."""

import time
import unittest

import launch_testing.actions
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f"{n}_joint" for n in ("waist", "shoulder", "elbow", "wrist_roll", "wrist_pitch")]
GOAL = [0.5, 1.2, -1.2, 0.3, -1.4]


def generate_test_description() -> LaunchDescription:
    sim = PathJoinSubstitution([FindPackageShare("arm_bringup"), "launch", "sim.launch.py"])
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sim), launch_arguments={"gui": "false"}.items()
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestMotion(unittest.TestCase):
    def setUp(self) -> None:
        rclpy.init()
        self.node = rclpy.create_node("motion_test")

    def tearDown(self) -> None:
        self.node.destroy_node()
        rclpy.shutdown()

    def test_the_arm_reaches_a_joint_goal(self) -> None:
        client = ActionClient(
            self.node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self.assertTrue(client.wait_for_server(timeout_sec=90.0), "controller never came up")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=GOAL, time_from_start=Duration(sec=2))
        ]
        # The action exists before the controller is active, and rejects goals until then.
        deadline = time.monotonic() + 60.0
        while True:
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self.node, sent, timeout_sec=30.0)
            if sent.result().accepted:
                break
            self.assertLess(time.monotonic(), deadline, "goal never accepted")
            time.sleep(0.5)
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, done, timeout_sec=60.0)
        self.assertEqual(done.result().result.error_code, 0)

        latest: dict[str, float] = {}
        self.node.create_subscription(
            JointState,
            "joint_states",
            lambda m: latest.update(zip(m.name, m.position, strict=False)),
            10,
        )
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for name, wanted in zip(JOINTS, GOAL, strict=True):
            self.assertAlmostEqual(latest[name], wanted, delta=0.01, msg=name)
