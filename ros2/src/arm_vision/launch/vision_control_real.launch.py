import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # 1. Include MoveIt (robot_state_publisher + move_group + rviz2)
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("moveit_config"),
                "launch",
                "main_real.launch.py",
            )
        )
    )

    # 2. Serial bridge (handles /dev/ttyACM0 + /joint_states + action/traj interfaces)
    serial_bridge = Node(
        package="arm_vision",
        executable="serial_bridge",
        name="serial_bridge",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "port": "/dev/ttyACM0",
            "baudrate": 115200,
        }],
    )

    # 3. Webcam
    usb_cam_node = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam",
        output="screen",
        parameters=[{
            "video_device": "/dev/video0",
            "pixel_format": "mjpeg2rgb",
            "image_width": 1280,
            "image_height": 720,
            "framerate": 30.0,
        }],
    )

    # 4. Jog bridge & hand controller (delayed 3s so move_group and /compute_ik are ready)
    jog_bridge = Node(
        package="arm_vision",
        executable="jog_bridge",
        name="jog_bridge",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    hand_controller = Node(
        package="arm_vision",
        executable="hand_controller",
        name="hand_controller",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    delayed_vision = TimerAction(
        period=3.0,
        actions=[jog_bridge, hand_controller],
    )

    return LaunchDescription([
        moveit_launch,
        serial_bridge,
        usb_cam_node,
        delayed_vision,
    ])