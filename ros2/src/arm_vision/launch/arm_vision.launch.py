from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    usb_cam_node = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam",
        output="screen",
        parameters=[{
            "video_device": "/dev/video0",
            "pixel_format": "yuyv",
            "image_width": 640,
            "image_height": 480,
            "framerate": 30.0,
        }],
    )

    # hand_controller = Node(
    #     package="arm_vision",
    #     executable="hand_controller",
    #     name="hand_controller",
    #     output="screen",
    # )

    return LaunchDescription([
        usb_cam_node,
        # hand_controller,
    ])