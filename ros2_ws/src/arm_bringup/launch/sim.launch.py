"""The arm in Gazebo with ros2_control. `gui:=false` runs without a window."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def generate_launch_description() -> LaunchDescription:
    bringup = FindPackageShare("arm_bringup")
    description = FindPackageShare("arm_description")
    gui = LaunchConfiguration("gui")
    urdf = Command(
        [
            "xacro ",
            PathJoinSubstitution([description, "urdf", "arm.urdf.xacro"]),
            " sim:=true controllers:=",
            PathJoinSubstitution([bringup, "config", "controllers.yaml"]),
        ]
    )
    world = LaunchConfiguration("world")
    # Started directly rather than through ros_gz_sim's launch file, which runs
    # Gazebo under a shell that swallows the shutdown signal and leaves it running.
    server_only = PythonExpression(["'' if '", gui, "' == 'true' else '-s'"])
    gazebo = ExecuteProcess(
        cmd=["ruby", FindExecutable(name="gz"), "sim", "-r", server_only, world],
        output="screen",
        additional_env={
            # Where Gazebo looks for the ros2_control plugin and the meshes.
            "GZ_SIM_SYSTEM_PLUGIN_PATH": EnvironmentVariable("LD_LIBRARY_PATH"),
            "GZ_SIM_RESOURCE_PATH": PathJoinSubstitution(
                [FindPackagePrefix("arm_description"), "share"]
            ),
        },
        on_exit=Shutdown(),
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "robotic_arm"],
    )
    params = PathJoinSubstitution([bringup, "config", "controllers.yaml"])
    controllers = [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--param-file", params],
        )
        for name in ("joint_state_broadcaster", "arm_controller", "gripper_controller")
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument(
                "world",
                default_value=PathJoinSubstitution([bringup, "worlds", "table.sdf"]),
            ),
            gazebo,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": ParameterValue(urdf, value_type=str),
                        "use_sim_time": True,
                    }
                ],
            ),
            spawn,
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/model/cylinder/pose@geometry_msgs/msg/Pose[gz.msgs.Pose",
                ],
            ),
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=controllers)),
        ]
    )
