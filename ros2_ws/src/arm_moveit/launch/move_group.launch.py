"""MoveIt's move_group for the simulated arm. `rviz:=true` adds the planning panel."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("arm_moveit"))
    description = Path(get_package_share_directory("arm_description"))
    config = (
        MoveItConfigsBuilder("robotic_arm", package_name="arm_moveit")
        .robot_description(file_path=str(description / "urdf" / "arm.urdf.xacro"))
        .robot_description_semantic(file_path="config/robotic_arm.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    sim_time = {"use_sim_time": True}
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="false"),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                parameters=[config.to_dict(), sim_time],
                output="log",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(share / "config" / "moveit.rviz")],
                condition=IfCondition(LaunchConfiguration("rviz")),
                parameters=[config.to_dict(), sim_time],
            ),
        ]
    )
