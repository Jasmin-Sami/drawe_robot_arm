import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    # Optional launch arguments
    serial_port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyACM0',
        description='Serial port for the Arduino (serial_bridge)',
    )
    baudrate_arg = DeclareLaunchArgument(
        'baudrate',
        default_value='115200',
        description='Serial baudrate for the Arduino',
    )

    # 1. Camera (usb_cam)
    usb_cam_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[{
            'video_device': '/dev/video0',
            'image_width': 640,
            'image_height': 480,
            'framerate': 30.0,
            'use_sim_time': False,
        }],
    )

    # 2. Hardware / Serial Bridge
    serial_bridge_node = Node(
        package='arm_vision',
        executable='serial_bridge',
        name='serial_bridge',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': LaunchConfiguration('baudrate'),
            'use_sim_time': False,
        }],
    )

    # 3. Jog Bridge
    jog_bridge_node = Node(
        package='arm_vision',
        executable='jog_bridge',
        name='jog_bridge',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    # 4. Vision Nodes (start after 2s so /image_raw is ready)
    hand_controller_node = Node(
        package='arm_vision',
        executable='hand_controller',
        name='hand_controller',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    face_id_node = Node(
        package='arm_vision',
        executable='face_recognition',
        name='face_id_node',
        output='screen',
        parameters=[{
            'show': False,
            'use_sim_time': False,
        }],
    )

    cam_display = Node(
        package='arm_vision',
        executable='cam_display',
        name='cam_display',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    # 5. Drawing Node (in its own terminal so manual keyboard input still works)
    trajectory_drawer_node = Node(
        package='arm_drawing',
        executable='trajectory_drawer',
        name='trajectory_drawer',
        output='screen',
        prefix='gnome-terminal --',
        parameters=[{'use_sim_time': False}],
    )

    # 6. Task Coordinator (starts last, after 4s, so all subscribers are listening)
    task_coordinator_node = Node(
        package='arm_drawing',
        executable='task_coordinator',
        name='task_coordinator',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    # MoveIt + RViz + ros2_control
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('moveit_config'),
                'launch',
                'main_real.launch.py',
            )
        ),
        launch_arguments={'use_sim_time': 'false'}.items(),
    )

    return LaunchDescription([
        # Enforces use_sim_time:=False globally across all included launches/nodes
        SetParameter(name='use_sim_time', value=False),
        serial_port_arg,
        baudrate_arg,
        moveit_launch,
        usb_cam_node,
        serial_bridge_node,
        jog_bridge_node,
        TimerAction(
            period=2.0,
            actions=[
                hand_controller_node,
                face_id_node,
                cam_display,
                trajectory_drawer_node,
            ],
        ),
        TimerAction(
            period=4.0,
            actions=[task_coordinator_node],
        ),
    ])