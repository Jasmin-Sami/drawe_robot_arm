import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    desc_pkg = get_package_share_directory("robot_arm_description")
    moveit_pkg = get_package_share_directory("moveit_config")

    # 1. Start Gazebo + ros2_control spawners
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_pkg, "launch", "gazebo.launch.py")
        )
    )

    # 2. Start MoveIt move_group after a 4-second delay for Gazebo spawn
    move_group = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(moveit_pkg, "launch", "move_group.launch.py")
                ),
                launch_arguments={"use_sim_time": "true"}.items(),
            )
        ],
    )

    # 3. Start RViz with MotionPlanning plugin
    rviz = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(moveit_pkg, "launch", "moveit_rviz.launch.py")
                ),
                launch_arguments={"use_sim_time": "true"}.items(),
            )
        ],
    )

    return LaunchDescription([
        gazebo,
        move_group,
        rviz,
    ])