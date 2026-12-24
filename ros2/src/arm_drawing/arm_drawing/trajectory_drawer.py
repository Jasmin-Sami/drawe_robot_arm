#!/usr/bin/env python3

# ======================================================
# IMPORTS
# ======================================================

import math
import queue
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    RobotState,
    RobotTrajectory,
)
from moveit_msgs.srv import GetPositionIK
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_drawing.letter_paths import (
    build_execution_sequence,
    get_letter_strokes,
)


# ======================================================
# CONFIGURATION
# ======================================================

# Letter dimensions in millimeters
LETTER_WIDTH_MM = 60.0
LETTER_HEIGHT_MM = 100.0

# Start positions regardless whether the start is computer vision or manual input
START_X_M = -0.150  # Start positions regardless whether the start is computer vision or manual input
START_Y_M = -0.030

# TCP height when the pen touches the paper (relative to base_link, meters).
# Default value until a new value arrives on /hand_controller/paper_z.
PAPER_Z_M = 0.083

PEN_LIFT = 0.08  # in meters, and is the amount of height the pen takes to be considered lifted

# Letters supported by the drawing system
SUPPORTED_LETTERS = ['M', 'J', 'O', 'A', 'K']

# Vertical movement step when approaching the paper
APPROACH_STEP_M = 0.005


# Tuning parameters just in case you need them
RADIAL_SCALE = 0.0
BASE_Y_LAG_BOOST = 0.0
Z_TILT_SLOPE = 0.0

# Joint limits in radians
JOINT_LIMITS = {
    'rotating_base_joint': (-1.5708, 1.5708),
    'shoulder_joint': (-1.5708, 1.5708),
    'forearm_joint': (-1.5708, 1.5708),
    'gripper_joint': (-1.5708, 1.5708),
}

# Small safety margin from joint limits
JOINT_LIMIT_MARGIN = 0.001


# ======================================================
# JOINT LIMIT HELPER
# ======================================================

def keep_inside_limits(joint_name, value):
    lower, upper = JOINT_LIMITS[joint_name]
    return min(
        max(value, lower + JOINT_LIMIT_MARGIN),
        upper - JOINT_LIMIT_MARGIN,
    )


# ======================================================
# MAIN DRAWING NODE
# ======================================================

class TrajectoryDrawer(Node):

    def __init__(self):
        super().__init__('trajectory_drawer')

        # Command queue shared with manual input thread
        self.command_queue = queue.Queue()

        # Computer Vision subscribers
        self.letter_sub = self.create_subscription(
            String,
            '/face_id/letter',
            self.letter_callback,
            10,
        )
        self.get_logger().info('Listening for recognized letters on /face_id/letter')

        self.paper_z_sub = self.create_subscription(
            Float64,
            '/hand_controller/paper_z',
            self.paper_z_callback,
            10,
        )
        self.get_logger().info('Listening for paper height on /hand_controller/paper_z')

        # MoveIt action clients
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        self.execute_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')

        # TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Inverse kinematics client
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')

        # Joint states
        self.current_joint_state = None
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
        )

        # Task coordinator publisher/subscriber
        self.drawing_complete_pub = self.create_publisher(
            Bool,
            '/drawer/drawing_complete',
            10,
        )
        self.state_subscription = self.create_subscription(
            String,
            '/task/state',
            self.task_change_callback,
            10,
        )
        self.state = None

        # Default paper height (updated via /hand_controller/paper_z)
        self.paper_z_m = PAPER_Z_M

    # ======================================================
    # CALLBACKS
    # ======================================================

    def task_change_callback(self, msg):
        self.state = msg.data

    def letter_callback(self, msg):
        letter = msg.data.strip().upper()
        if letter not in SUPPORTED_LETTERS:
            self.get_logger().warning(f'Unsupported CV letter received: {letter}')
            return

        self.command_queue.put(('vision', letter))
        self.get_logger().info(f'Face ID received and queued: {letter}')

    def paper_z_callback(self, msg):
        new_z = msg.data
        if not math.isfinite(new_z):
            self.get_logger().warning(f'Invalid paper Z received: {new_z}')
            return

        self.paper_z_m = new_z
        self.get_logger().info(
            f'Paper Z updated: {self.paper_z_m:.4f} m ({self.paper_z_m * 1000.0:.1f} mm)'
        )

    def joint_state_callback(self, msg):
        self.current_joint_state = msg

    # ======================================================
    # INVERSE KINEMATICS
    # ======================================================

    def calculate_ik(self, pose, seed_state):
        request = GetPositionIK.Request()
        request.ik_request.group_name = 'arm'
        request.ik_request.ik_link_name = 'tcp_link'
        request.ik_request.pose_stamped = PoseStamped()
        request.ik_request.pose_stamped.header.frame_id = 'base_link'
        request.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        request.ik_request.pose_stamped.pose = pose
        request.ik_request.robot_state = seed_state
        request.ik_request.avoid_collisions = False
        request.ik_request.timeout = Duration(sec=1, nanosec=0)

        future = self.ik_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()

        if response is None:
            self.get_logger().error('IK service call failed.')
            return None

        if response.error_code.val != 1:
            self.get_logger().error(
                f'IK failed with error code: {response.error_code.val}'
            )
            return None

        return response.solution

    # ======================================================
    # INTERPOLATION
    # ======================================================

    def interpolate_points(self, start, end, max_distance=1.0):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        distance = (dx**2 + dy**2) ** 0.5
        number_of_steps = max(1, int(distance / max_distance) + 1)

        points = []
        for i in range(1, number_of_steps + 1):
            ratio = i / number_of_steps
            points.append((start[0] + dx * ratio, start[1] + dy * ratio))
        return points

    # ======================================================
    # BUILD IK-BASED DRAWING TRAJECTORY
    # ======================================================

    def build_ik_trajectory(self, strokes, start_pose):
        self.get_logger().info('Building drawing trajectory using sequential IK...')

        if not self.ik_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('IK service /compute_ik is not available!')
            return None

        start_x = start_pose.position.x
        start_y = start_pose.position.y
        start_z = start_pose.position.z
        orientation = start_pose.orientation

        draw_z = self.paper_z_m
        lift_z = self.paper_z_m + PEN_LIFT

        self.get_logger().info(f'Paper height (TCP z): {draw_z * 1000.0:.1f} mm')

        joint_names = [
            'rotating_base_joint',
            'shoulder_joint',
            'forearm_joint',
            'gripper_joint',
        ]

        if self.current_joint_state is None:
            self.get_logger().info('Waiting for current joint states...')
            start_wait = time.time()
            while self.current_joint_state is None:
                rclpy.spin_once(self, timeout_sec=0.1)
                if time.time() - start_wait > 10.0:
                    self.get_logger().error('Could not receive joint states.')
                    return None

        current_joint_state = self.current_joint_state
        seed_state = RobotState()
        seed_state.joint_state = current_joint_state
        seed_state.is_diff = False

        current_positions = dict(
            zip(current_joint_state.name, current_joint_state.position)
        )
        if not all(name in current_positions for name in joint_names):
            self.get_logger().error('Current joint states are missing arm joints.')
            return None

        trajectory = JointTrajectory()
        trajectory.joint_names = joint_names

        initial_point = JointTrajectoryPoint()
        initial_point.positions = [current_positions[name] for name in joint_names]
        initial_point.time_from_start = Duration(sec=0, nanosec=0)
        trajectory.points.append(initial_point)

        current_xy = (0.0, 0.0)
        elapsed_time = 0.0
        last_good_positions = None

        actions = build_execution_sequence(strokes)

        # Initial vertical approach down to lift_z
        approach_heights = []
        height = start_z - APPROACH_STEP_M
        while height > lift_z:
            approach_heights.append(height)
            height -= APPROACH_STEP_M
        approach_heights.append(lift_z)

        actions.insert(0, {
            'action': 'APPROACH',
            'heights': approach_heights,
        })

        for action_index, action in enumerate(actions):
            action_type = action['action']
            target_points = []

            if action_type == 'APPROACH':
                for approach_z in action['heights']:
                    target_points.append((0.0, 0.0, approach_z))

            elif action_type == 'MOVE_TO_START':
                current_xy = action['point']
                target_points.append((current_xy[0], current_xy[1], lift_z))

            elif action_type == 'PEN_DOWN':
                target_points.append((current_xy[0], current_xy[1], draw_z))

            elif action_type == 'DRAW':
                for point in action['points']:
                    dense_points = self.interpolate_points(
                        current_xy,
                        point,
                        max_distance=2.5,
                    )
                    for x_mm, y_mm in dense_points:
                        target_points.append((x_mm, y_mm, draw_z))
                    current_xy = point

            elif action_type == 'PEN_UP':
                target_points.append((current_xy[0], current_xy[1], lift_z))

            self.get_logger().info(
                f'Processing action {action_index + 1}/{len(actions)}: {action_type}'
            )

            RADIAL_SCALE = 0.0
            BASE_Y_LAG_BOOST = 0.0
            Z_TILT_SLOPE = 0.0
            start_r = (start_x**2 + start_y**2) ** 0.5

            for x_mm, y_mm, target_z in target_points:
                target_pose = Pose()

                raw_x = start_x - y_mm / 1000.0
                raw_y = start_y + x_mm / 1000.0

                raw_r = (raw_x**2 + raw_y**2) ** 0.5
                delta_r = max(0.0, raw_r - start_r)

                target_x = raw_x - delta_r * RADIAL_SCALE
                target_y = raw_y + (x_mm / 1000.0) * BASE_Y_LAG_BOOST

                delta_x = abs(target_x) - abs(start_x)
                target_z_comp = target_z + (delta_x * Z_TILT_SLOPE)

                target_pose.position.x = target_x
                target_pose.position.y = target_y
                target_pose.position.z = target_z_comp
                target_pose.orientation = orientation

                solution = self.calculate_ik(target_pose, seed_state)
                if solution is None:
                    self.get_logger().error(f'IK FAILED during action: {action_type}')
                    self.get_logger().error(
                        f'Letter coordinates: x={x_mm:.2f} mm, y={y_mm:.2f} mm'
                    )
                    self.get_logger().error(
                        f'Base target position: '
                        f'x={target_pose.position.x:.4f}, '
                        f'y={target_pose.position.y:.4f}, '
                        f'z={target_pose.position.z:.4f}'
                    )
                    if last_good_positions is not None:
                        self.get_logger().error(
                            'Last successful joint values (rad): '
                            + ', '.join(
                                f'{name}={value:.4f}'
                                for name, value in zip(joint_names, last_good_positions)
                            )
                        )
                    return None

                positions_by_name = dict(
                    zip(solution.joint_state.name, solution.joint_state.position)
                )
                if not all(name in positions_by_name for name in joint_names):
                    self.get_logger().error(
                        'IK solution is missing one or more arm joints.'
                    )
                    return None

                trajectory_point = JointTrajectoryPoint()
                trajectory_point.positions = [
                    keep_inside_limits(name, positions_by_name[name])
                    for name in joint_names
                ]

                max_speed_rad_s = 0.6
                if last_good_positions is None:
                    dt = 0.5
                else:
                    max_delta = max(
                        abs(new_pos - old_pos)
                        for new_pos, old_pos in zip(
                            trajectory_point.positions, last_good_positions
                        )
                    )
                    dt = max(0.05, max_delta / max_speed_rad_s)

                elapsed_time += dt
                trajectory_point.time_from_start = Duration(
                    sec=int(elapsed_time),
                    nanosec=int((elapsed_time % 1.0) * 1_000_000_000),
                )

                trajectory.points.append(trajectory_point)
                last_good_positions = trajectory_point.positions

                if action_type != 'DRAW' or len(trajectory.points) % 10 == 0:
                    self.get_logger().info(
                        f'[{action_type}] x={x_mm:.1f} y={y_mm:.1f} mm -> '
                        + ', '.join(
                            f'{name}={value:.3f}'
                            for name, value in zip(
                                joint_names, trajectory_point.positions
                            )
                        )
                    )

                seed_state = solution

        if not trajectory.points:
            self.get_logger().error('No trajectory points were generated.')
            return None

        self.get_logger().info(
            f'IK trajectory generated successfully: {len(trajectory.points)} points.'
        )
        return trajectory

    # ======================================================
    # MOVE ARM TO INITIAL POSITION
    # ======================================================

    def move_arm(self):
        self.get_logger().info('Waiting for MoveIt...')
        if not self.move_group_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('MoveIt action server not available!')
            return False

        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1

        joint_targets = {
            'rotating_base_joint': 0.0,
            'shoulder_joint': -0.18,
            'forearm_joint': 1.047197,
            'gripper_joint': 1.396,
        }

        constraints = Constraints()
        for joint_name, target_position in joint_targets.items():
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = joint_name
            joint_constraint.position = target_position
            joint_constraint.tolerance_above = 0.01
            joint_constraint.tolerance_below = 0.01
            joint_constraint.weight = 1.0
            constraints.joint_constraints.append(joint_constraint)

        goal.request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = False

        self.get_logger().info('Sending movement request to MoveIt...')
        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Movement request rejected!')
            return False

        self.get_logger().info('Goal accepted. Waiting for execution...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()

        if wrapped_result is None:
            self.get_logger().error('No result received from MoveIt!')
            return False

        if wrapped_result.result.error_code.val == 1:
            self.get_logger().info('Movement completed successfully!')
            return True

        self.get_logger().error(
            f'Movement failed. MoveIt error code: {wrapped_result.result.error_code.val}'
        )
        return False

    # ======================================================
    # MOVE TCP TO FIXED START X/Y AND PAPER_Z
    # ======================================================

    def move_to_paper(self, duration_sec=1.5):
        self.get_logger().info(
            f'Moving TCP to start ({START_X_M:.3f}, {START_Y_M:.3f}, {self.paper_z_m:.4f})...'
        )

        if not self.ik_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('IK service /compute_ik is not available!')
            return False

        if not self.execute_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('ExecuteTrajectory action server not available!')
            return False

        start_wait = time.monotonic()
        while not self.tf_buffer.can_transform('base_link', 'tcp_link', rclpy.time.Time()):
            if time.monotonic() - start_wait > 10.0:
                self.get_logger().error('TCP transform not available!')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        transform = self.tf_buffer.lookup_transform(
            'base_link', 'tcp_link', rclpy.time.Time()
        )

        start_wait = time.monotonic()
        while self.current_joint_state is None:
            if time.monotonic() - start_wait > 10.0:
                self.get_logger().error('Could not receive joint states.')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        target_pose = Pose()
        target_pose.position.x = START_X_M
        target_pose.position.y = START_Y_M
        target_pose.position.z = self.paper_z_m + PEN_LIFT
        target_pose.orientation = transform.transform.rotation

        seed_state = RobotState()
        seed_state.joint_state = self.current_joint_state
        seed_state.is_diff = False

        solution = self.calculate_ik(target_pose, seed_state)
        if solution is None:
            self.get_logger().error(
                f'IK failed for paper_z={self.paper_z_m:.4f} m at '
                f'x={target_pose.position.x:.4f}, y={target_pose.position.y:.4f}'
            )
            return False

        joint_names = [
            'rotating_base_joint',
            'shoulder_joint',
            'forearm_joint',
            'gripper_joint',
        ]
        current_pos = dict(
            zip(self.current_joint_state.name, self.current_joint_state.position)
        )
        target_pos = dict(
            zip(solution.joint_state.name, solution.joint_state.position)
        )

        if not all(n in current_pos and n in target_pos for n in joint_names):
            self.get_logger().error('Missing arm joints for move_to_paper.')
            return False

        traj = JointTrajectory()
        traj.joint_names = joint_names

        pt_start = JointTrajectoryPoint()
        pt_start.positions = [current_pos[n] for n in joint_names]
        pt_start.time_from_start = Duration(sec=0, nanosec=0)

        pt_end = JointTrajectoryPoint()
        pt_end.positions = [keep_inside_limits(n, target_pos[n]) for n in joint_names]
        pt_end.time_from_start = Duration(
            sec=int(duration_sec),
            nanosec=int((duration_sec % 1.0) * 1_000_000_000),
        )
        traj.points.extend([pt_start, pt_end])

        goal = ExecuteTrajectory.Goal()
        robot_traj = RobotTrajectory()
        robot_traj.joint_trajectory = traj
        goal.trajectory = robot_traj

        future = self.execute_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('move_to_paper trajectory rejected!')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped = result_future.result()

        if wrapped is not None and wrapped.result.error_code.val == 1:
            self.get_logger().info('Reached paper.')
            return True

        self.get_logger().error('Failed to reach paper.')
        return False

    # ======================================================
    # PLAN & EXECUTE A LETTER
    # ======================================================

    def plan_letter(self, letter):
        self.get_logger().info(f'Preparing IK-based drawing for letter: {letter}')

        try:
            strokes = get_letter_strokes(
                letter,
                width=LETTER_WIDTH_MM,
                height=LETTER_HEIGHT_MM,
            )
            self.get_logger().info(
                f'Letter dimensions: {LETTER_WIDTH_MM} x {LETTER_HEIGHT_MM} mm'
            )
        except ValueError as error:
            self.get_logger().error(str(error))
            return

        self.get_logger().info('Waiting for current TCP transform...')
        start_time = time.monotonic()
        while not self.tf_buffer.can_transform(
            'base_link', 'tcp_link', rclpy.time.Time()
        ):
            if time.monotonic() - start_time > 10.0:
                self.get_logger().error('TCP transform not available!')
                return
            rclpy.spin_once(self, timeout_sec=0.1)

        transform = self.tf_buffer.lookup_transform(
            'base_link', 'tcp_link', rclpy.time.Time()
        )

        start_pose = Pose()
        start_pose.position.x = transform.transform.translation.x
        start_pose.position.y = transform.transform.translation.y
        start_pose.position.z = transform.transform.translation.z
        start_pose.orientation = transform.transform.rotation

        self.get_logger().info(
            f'Start TCP: '
            f'x={start_pose.position.x:.4f}, '
            f'y={start_pose.position.y:.4f}, '
            f'z={start_pose.position.z:.4f}'
        )

        trajectory = self.build_ik_trajectory(strokes, start_pose)
        if trajectory is None:
            self.get_logger().error(
                'Drawing cancelled because trajectory generation was incomplete.'
            )
            return

        self.get_logger().info(f'Letter {letter} trajectory is ready.')
        self.execute_cartesian_trajectory(trajectory)

    def execute_cartesian_trajectory(self, trajectory):
        self.get_logger().info('Waiting for ExecuteTrajectory action server...')
        if not self.execute_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('ExecuteTrajectory action server not available!')
            return

        goal = ExecuteTrajectory.Goal()
        robot_trajectory = RobotTrajectory()
        robot_trajectory.joint_trajectory = trajectory
        goal.trajectory = robot_trajectory

        self.get_logger().info('Sending IK-based trajectory for execution...')
        future = self.execute_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Trajectory execution rejected!')
            return

        self.get_logger().info('Trajectory accepted. Waiting for execution...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()

        if wrapped_result is None:
            self.get_logger().error('No trajectory execution result received!')
            return

        if wrapped_result.result.error_code.val == 1:
            self.get_logger().info('Drawing trajectory executed successfully!')
        else:
            self.get_logger().error(
                f'Trajectory execution failed. '
                f'MoveIt error code: {wrapped_result.result.error_code.val}'
            )


# ======================================================
# MANUAL INPUT THREAD
# ======================================================

def manual_input_thread(command_queue, input_ready):
    while True:
        input_ready.wait()
        input_ready.clear()

        try:
            letter = input(
                "\nChoose a letter (M, J, O, A, K), or q to quit: "
            ).strip().upper()
        except EOFError:
            command_queue.put(('quit', None))
            return

        if letter in ('Q', 'QUIT', 'EXIT'):
            command_queue.put(('quit', None))
            return

        command_queue.put(('manual', letter))


# ======================================================
# MAIN FUNCTION
# ======================================================

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryDrawer()

    input_ready = threading.Event()
    input_ready.set()

    input_thread = threading.Thread(
        target=manual_input_thread,
        args=(node.command_queue, input_ready),
        daemon=True,
    )
    input_thread.start()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            if node.state != 'DRAWING':
                continue

            try:
                source, letter = node.command_queue.get_nowait()
            except queue.Empty:
                continue

            if source == 'quit':
                break

            if letter not in SUPPORTED_LETTERS:
                print(
                    f"Invalid letter: {letter}. Supported letters: M, J, O, A, K"
                )
                input_ready.set()
                continue

            node.get_logger().info(f'Starting letter {letter} from {source}')

            if node.move_arm():
                if node.move_to_paper():
                    node.plan_letter(letter)

            print("\nDrawing finished. Ready for the next letter.")
            node.drawing_complete_pub.publish(Bool(data=True))
            input_ready.set()

    except KeyboardInterrupt:
        print("\nDrawing interrupted.")

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()