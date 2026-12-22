import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    moveit_pkg = get_package_share_directory("moveit_config")

    hardware_port = LaunchConfiguration("hardware_port")
    start_hardware = LaunchConfiguration("start_hardware")

    moveit_config = (
        MoveItConfigsBuilder(
            "robot_arm_description",
            package_name="moveit_config"
        )
        .robot_description(
            file_path="config/robot_arm_description.urdf.xacro",
            mappings={"use_gazebo": "false"},
        )
        .to_moveit_configs()
    )

    # Publish the robot model and TF.
    robot_state_pub = TimerAction(
        period=1.0,
        actions=[
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[
                    moveit_config.robot_description,
                    {"use_sim_time": False},
                ],
            )
        ],
    )

    # Start MoveIt.
    move_group = TimerAction(
        period=3.5,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        moveit_pkg,
                        "launch",
                        "move_group.launch.py"
                    )
                ),
                launch_arguments={
                    "use_sim_time": "false"
                }.items(),
            )
        ],
    )

    # Start RViz.
    rviz = TimerAction(
        period=4.5,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        moveit_pkg,
                        "launch",
                        "moveit_rviz.launch.py"
                    )
                ),
                launch_arguments={
                    "use_sim_time": "false"
                }.items(),
            )
        ],
    )

    # Hardware serial bridge.
    # Disabled by default because it sends the calibrated HOME pose
    # immediately after opening the serial port.
    serial_bridge = Node(
        package="arm_vision",
        executable="serial_bridge",
        name="serial_bridge",
        output="screen",
        parameters=[
            {
                "port": hardware_port,
                "baudrate": 115200,
            }
        ],
        condition=IfCondition(start_hardware),
    )

    # Manual drawing node. No face-recognition node is launched.
    trajectory_drawer = TimerAction(
        period=7.0,
        actions=[
            Node(
                package="arm_drawing",
                executable="trajectory_drawer",
                name="trajectory_drawer",
                output="screen",
                condition=IfCondition(start_hardware),
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "start_hardware",
            default_value="false",
            description="Enable the Arduino serial bridge and drawing node.",
        ),
        DeclareLaunchArgument(
            "hardware_port",
            default_value="/dev/ttyACM0",
            description="Arduino serial device.",
        ),
        robot_state_pub,
        move_group,
        rviz,
        serial_bridge,
        trajectory_drawer,
    ])
