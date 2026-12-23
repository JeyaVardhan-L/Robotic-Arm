"""One command: Gazebo, controllers, MoveIt and the pick-and-place task.

ros2 launch arm_app demo.launch.py
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include(package: str, name: str, **arguments: object) -> IncludeLaunchDescription:
    path = PathJoinSubstitution([FindPackageShare(package), "launch", name])
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def generate_launch_description() -> LaunchDescription:
    def number(name: str) -> ParameterValue:
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    task = Node(
        package="arm_app",
        executable="pick_and_place",
        parameters=[
            {
                "use_sim_time": True,
                "place_x": number("place_x"),
                "place_y": number("place_y"),
                "fault_offset_m": number("fault_offset_m"),
                "record": ParameterValue(LaunchConfiguration("record"), value_type=str),
            }
        ],
        output="screen",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("place_x", default_value="0.09"),
            DeclareLaunchArgument("place_y", default_value="0.11"),
            DeclareLaunchArgument("fault_offset_m", default_value="0.0"),
            DeclareLaunchArgument("record", default_value=""),
            # Leave the simulation open to look at when there is a window.
            DeclareLaunchArgument("exit_when_done", default_value="false"),
            include("arm_bringup", "sim.launch.py", gui=LaunchConfiguration("gui")),
            include("arm_moveit", "move_group.launch.py", rviz=LaunchConfiguration("rviz")),
            task,
            RegisterEventHandler(
                OnProcessExit(target_action=task, on_exit=[EmitEvent(event=Shutdown())]),
                condition=IfCondition(LaunchConfiguration("exit_when_done")),
            ),
        ]
    )
