import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_pkg = get_package_share_directory("moveit_config")

    # Build MoveIt config with use_gazebo:=false so TopicBasedSystem loads
    moveit_config = (
        MoveItConfigsBuilder("robot_arm_description", package_name="moveit_config")
        .robot_description(
            file_path="config/robot_arm_description.urdf.xacro",
            mappings={"use_gazebo": "false"},
        )
        .to_moveit_configs()
    )

    ros2_controllers_path = os.path.join(moveit_pkg, "config", "ros2_controllers.yaml")

    # 2. ros2_control_node (replaces Gazebo's gz_ros2_control plugin)
   
    # 1. robot_state_publisher (replaces Gazebo's)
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


    # 4. MoveIt move_group (use_sim_time = false)
    move_group = TimerAction(
        period=3.5,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(moveit_pkg, "launch", "move_group.launch.py")
                ),
                launch_arguments={"use_sim_time": "false"}.items(),
            )
        ],
    )

    # 5. RViz (use_sim_time = false)
    rviz = TimerAction(
        period=4.5,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(moveit_pkg, "launch", "moveit_rviz.launch.py")
                ),
                launch_arguments={"use_sim_time": "false"}.items(),
            )
        ],
    )
    
    
    # 6. Arduino / PCA9685 serial bridge (uncomment and match your package/executable name)
    serial_bridge = Node(
        package="arm_vision",
        executable="serial_bridge",
        output="screen",
        parameters=[{"port": "/dev/ttyACM0", "baudrate": 115200}],
    )


    return LaunchDescription([
        robot_state_pub,
        move_group,
        rviz,
        serial_bridge,
    ])