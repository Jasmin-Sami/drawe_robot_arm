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
            "pixel_format": "mjpeg2rgb",
            "image_width": 1280,
            "image_height": 720,
            "framerate": 30.0,
        }],
    )

    hand_controller = Node(
        package="arm_vision",
        executable="hand_controller",
        name="hand_controller",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )
    
    jog_bridge = Node(
        package="arm_vision",
        executable="jog_bridge",
        name="jog_bridge",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )


    return LaunchDescription([
        usb_cam_node,
        hand_controller,
        jog_bridge,
    ])
    
    