from launch import LaunchDescription
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "robot_arm_description", package_name="moveit_config"
    ).to_moveit_configs()

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=False),
        SetParameter(name="trajectory_execution.allowed_execution_duration_scaling", value=2.0),
        SetParameter(name="trajectory_execution.allowed_goal_duration_margin", value=2.0),
        SetParameter(name="trajectory_execution.execution_duration_monitoring", value=False),
        generate_move_group_launch(moveit_config),
    ])