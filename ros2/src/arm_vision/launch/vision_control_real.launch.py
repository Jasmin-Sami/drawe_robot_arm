import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    # 1. Include MoveIt (robot_state_publisher + move_group + rviz2)
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("moveit_config"),
                "launch",
                "main_real.launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": "false",
            "use_rviz": "false",
        }.items(),
    )

    # 2. Serial bridge (handles /dev/ttyACM0 + /joint_states + action/traj interfaces)
    # serial_bridge = Node(
    #     package="arm_vision",
    #     executable="serial_bridge",
    #     name="serial_bridge",
    #     output="screen",
    #     parameters=[{
    #         "use_sim_time": False,
    #         "port": "/dev/ttyACM0",
    #         "baudrate": 115200,
    #     }],
    # )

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
            "use_sim_time": False,
        }],
    )

    # 4. Vision & control nodes (delayed 3s so move_group, /compute_ik, and /image_raw are ready)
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

    face_recognition = Node(
        package="arm_vision",
        executable="face_recognition",
        name="face_id_node",
        output="screen",
        parameters=[{
            "show": False,
            "use_sim_time": False,
        }],
    )

    cam_display = Node(
        package="arm_vision",
        executable="cam_display",
        name="cam_display",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    # 5. Trajectory drawer (own terminal so manual keyboard input still works)
    trajectory_drawer = Node(
        package="arm_drawing",
        executable="trajectory_drawer",
        name="trajectory_drawer",
        output="screen",
        prefix="gnome-terminal --",
        parameters=[{"use_sim_time": False}],
    )

    # 6. Task coordinator & manual state selector UI (delayed 5s so all subscribers are listening)
    task_coordinator = Node(
        package="arm_drawing",
        executable="task_coordinator",
        name="task_coordinator",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    state_selector = Node(
        package="arm_drawing",
        executable="state_selector",
        name="state_selector",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    delayed_vision = TimerAction(
        period=3.0,
        actions=[
            jog_bridge,
            hand_controller,
            face_recognition,
            cam_display,
            trajectory_drawer,
        ],
    )

    delayed_coordinator = TimerAction(
        period=5.0,
        actions=[
            task_coordinator,
            state_selector,
        ],
    )

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=False),
        moveit_launch,
        # serial_bridge,
        usb_cam_node,
        delayed_vision,
        delayed_coordinator,
    ])