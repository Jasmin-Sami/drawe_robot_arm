import rclpy
import queue
import threading

from rclpy.node import Node
from rclpy.action import ActionClient

import time

from sensor_msgs.msg import JointState
from std_msgs.msg import String,Float64

from geometry_msgs.msg import Pose, PoseStamped

from moveit_msgs.action import MoveGroup, ExecuteTrajectory

from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    RobotState,
    RobotTrajectory
)

from moveit_msgs.srv import (
    GetCartesianPath,
    GetPositionIK
)

from trajectory_msgs.msg import (
    JointTrajectory,
    JointTrajectoryPoint
)

from builtin_interfaces.msg import Duration

from tf2_ros import (
    Buffer,
    TransformListener
)

from arm_drawing.letter_paths import (
    get_letter_strokes,
    build_execution_sequence
)

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

LETTER_WIDTH_MM = 60.0
LETTER_HEIGHT_MM = 80.0

# Height of the TCP (in base_link) when the pen touches the paper.
# The TCP is between the gripper jaws, not at the pen tip, so this is
# about the length of the pen below the TCP. 50 mm is a working value for
# the simulation; later it will come from the computer vision.
PAPER_Z_M = 0.05

SUPPORTED_LETTERS = ['M', 'J', 'O', 'A', 'K']

# How many trajectory points ahead we look for when matching the real
# arm position to the planned trajectory (used by the RViz path).
PROGRESS_WINDOW = 15

# Vertical step used when lowering the TCP from its start height
# down to the paper at the beginning of the drawing.
APPROACH_STEP_M = 0.005

# Joint limits from the URDF (rad). Commands are kept slightly inside them
# so the robot is never left exactly on a limit (MoveIt rejects that state).
JOINT_LIMITS = {
    'rotating_base_joint': (-3.14, 3.14),
    'shoulder_joint': (-1.5708, 1.5708),
    'forearm_joint': (-1.5708, 1.5708),
    'gripper_joint': (-1.5708, 1.5708)
}
JOINT_LIMIT_MARGIN = 0.001

# Maximum Z difference allowed to consider the pen touching the paper
PEN_DOWN_Z_TOLERANCE_M = 0.002


def keep_inside_limits(joint_name, value):

    lower, upper = JOINT_LIMITS[joint_name]

    return min(
        max(value, lower + JOINT_LIMIT_MARGIN),
        upper - JOINT_LIMIT_MARGIN
    )


class TrajectoryDrawer(Node):

    def __init__(self):

        super().__init__('trajectory_drawer')

        # Queue for manual and computer-vision letters
        self.command_queue = queue.Queue()

        # Receive recognized letters from Face Recognition
        self.letter_sub = self.create_subscription(
            String,
            '/face_id/letter',
            self.letter_callback,
            10
        )

        self.get_logger().info(
            'Listening for recognized letters on /face_id/letter'
        )

        # Receive paper height from Computer Vision
        self.paper_z_sub = self.create_subscription(
            Float64,
            '/vision/paper_z',
            self.paper_z_callback,
            10
        )

        self.get_logger().info(
            'Listening for paper height on /vision/paper_z'
        )

        # MoveGroup action client
        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )

        # Cartesian path service
        self.cartesian_client = self.create_client(
            GetCartesianPath,
            '/compute_cartesian_path'
        )

        # Execute trajectory action
        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            '/execute_trajectory'
        )

        # TF listener
        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Inverse Kinematics service
        self.ik_client = self.create_client(
            GetPositionIK,
            '/compute_ik'
        )

        # Current robot joint states
        self.current_joint_state = None

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # TCP actual path publisher
        self.path_publisher = self.create_publisher(
            Marker,
            '/tcp_path',
            10
        )

        # Path tracking variables
        # Only the pen-down parts are stored: one list of points per stroke
        self.path_tracking_active = False
        self.path_strokes = []
        self.pen_is_down = False
        self.lowest_tcp_z = None

        # Planned trajectory points as (joint positions, is_drawing).
        # The real arm position is matched to them to know when it draws.
        self.planned_points = []
        self.planned_joint_names = []
        self.progress_index = 0

        # TCP positions the drawing should pass through (to check the shape)
        self.planned_targets = []

        # Height of the paper in base_link (m). It can be changed while the
        # program runs, and later it will come from the computer vision.
        self.paper_z_m = PAPER_Z_M

        # Sample TCP position at approximately 30 Hz
        self.path_timer = self.create_timer(
            0.033,
            self.track_tcp_path
        )

    # --------------------------------------------------
    # COMPUTER VISION LETTER CALLBACK
    # --------------------------------------------------

    def letter_callback(self, msg):

        letter = msg.data.strip().upper()

        if letter not in SUPPORTED_LETTERS:
            self.get_logger().warning(
                f'Unsupported CV letter received: {letter}'
            )
            return

        self.command_queue.put(('vision', letter))

        self.get_logger().info(
            f'CV letter received and queued: {letter}'
        )

    def paper_z_callback(self, msg):

        new_z = msg.data

        # Accept only positive, finite values in meters
        if not (0.0 < new_z < float('inf')):
            self.get_logger().warning(
                f'Invalid paper Z received: {new_z}'
            )
            return

        self.paper_z_m = new_z

        self.get_logger().info(
            f'Paper Z updated: {self.paper_z_m:.4f} m '
            f'({self.paper_z_m * 1000.0:.1f} mm)'
        )

    # --------------------------------------------------
    # TCP PATH TRACKING
    # --------------------------------------------------

    def publish_tcp_path(self):

        marker = Marker()

        marker.header.frame_id = 'base_link'

        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'tcp_actual_path'

        marker.id = 0

        # LINE_LIST draws a separate segment for every pair of points,
        # so there is no line between two different strokes.
        marker.type = Marker.LINE_LIST

        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.0015

        marker.color.r = 0.0

        marker.color.g = 0.7

        marker.color.b = 1.0

        marker.color.a = 1.0

        for stroke in self.path_strokes:

            for first, second in zip(stroke[:-1], stroke[1:]):

                marker.points.append(first)

                marker.points.append(second)

        self.path_publisher.publish(marker)


    def pen_is_drawing(self):

        # Find which planned point the real arm is closest to
        # (looking only forward), and check if that point is a DRAW point.
        if self.current_joint_state is None:

            return False

        actual = dict(
            zip(
                self.current_joint_state.name,
                self.current_joint_state.position
            )
        )

        if not all(name in actual for name in self.planned_joint_names):

            return False

        last = self.progress_index

        window = self.planned_points[last:last + PROGRESS_WINDOW]

        if not window:

            return False

        def distance(planned):

            return max(
                abs(planned_value - actual[name])
                for name, planned_value in zip(
                    self.planned_joint_names,
                    planned[0]
                )
            )

        best = min(range(len(window)), key=lambda i: distance(window[i]))

        self.progress_index = last + best

        return self.planned_points[self.progress_index][1]


    def track_tcp_path(self):

        if not self.path_tracking_active:
            return

        try:

            transform = self.tf_buffer.lookup_transform(
                'base_link',
                'tcp_link',
                rclpy.time.Time()
            )

            point = Point()

            point.x = transform.transform.translation.x
            point.y = transform.transform.translation.y
            point.z = transform.transform.translation.z

            if (
                self.lowest_tcp_z is None
                or point.z < self.lowest_tcp_z
            ):
                self.lowest_tcp_z = point.z

            # Detect pen-down using the actual TCP height
            # instead of comparing joint trajectory points.
            pen_down = (
                abs(point.z - self.paper_z_m)
                <= PEN_DOWN_Z_TOLERANCE_M
            )

            if pen_down:

                # Start a new stroke whenever the pen touches the paper
                if not self.pen_is_down:
                    self.path_strokes.append([])

                self.path_strokes[-1].append(point)

                self.publish_tcp_path()

            self.pen_is_down = pen_down

        except Exception as error:

            self.get_logger().warning(
                f'Could not track TCP: {error}'
            )


    def start_tcp_tracking(self):

        # Every letter is drawn in the same place, so the previous
        # letter is removed from RViz before the new one starts.
        self.path_strokes = []

        self.pen_is_down = False

        self.progress_index = 0

        self.lowest_tcp_z = None

        marker = Marker()

        marker.header.frame_id = 'base_link'

        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'tcp_actual_path'

        marker.id = 0

        marker.action = Marker.DELETE

        self.path_publisher.publish(marker)

        self.path_tracking_active = True

        self.get_logger().info(
            'TCP path tracking started.'
        )


    def stop_tcp_tracking(self):

        self.path_tracking_active = False

        self.publish_tcp_path()

        recorded_points = sum(
            len(stroke) for stroke in self.path_strokes
        )

        lowest_z_mm = 0.0

        if self.lowest_tcp_z is not None:

            lowest_z_mm = self.lowest_tcp_z * 1000.0

        self.get_logger().info(
            f'TCP path tracking stopped. '
            f'Strokes: {len(self.path_strokes)}, '
            f'recorded points: {recorded_points}, '
            f'lowest TCP z reached: {lowest_z_mm:.1f} mm'
        )

        # Distance (mm) between the real drawn points and the planned ones.
        # Small = the letter was drawn as planned.
        errors = []

        for stroke in self.path_strokes:

            for point in stroke:

                errors.append(min(
                    (
                        (point.x - x) ** 2
                        + (point.y - y) ** 2
                        + (point.z - z) ** 2
                    ) ** 0.5
                    for x, y, z in self.planned_targets
                ) * 1000.0)

        if errors:

            self.get_logger().info(
                f'Shape error vs plan: '
                f'mean {sum(errors) / len(errors):.1f} mm, '
                f'max {max(errors):.1f} mm'
            )

    # --------------------------------------------------
    # JOINT STATE CALLBACK
    # --------------------------------------------------

    def joint_state_callback(self, msg):

        self.current_joint_state = msg

    # --------------------------------------------------
    # INVERSE KINEMATICS
    # --------------------------------------------------

    def calculate_ik(self, pose, seed_state):

        request = GetPositionIK.Request()

        request.ik_request.group_name = 'arm'

        request.ik_request.ik_link_name = 'tcp_link'

        request.ik_request.pose_stamped = PoseStamped()

        request.ik_request.pose_stamped.header.frame_id = 'base_link'

        request.ik_request.pose_stamped.header.stamp = (
            self.get_clock().now().to_msg()
        )

        request.ik_request.pose_stamped.pose = pose

        request.ik_request.robot_state = seed_state

        request.ik_request.avoid_collisions = False

        request.ik_request.timeout = Duration(
            sec=1,
            nanosec=0
        )

        future = self.ik_client.call_async(request)

        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response is None:

            self.get_logger().error(
                'IK service call failed.'
            )

            return None

        if response.error_code.val != 1:

            self.get_logger().error(
                f'IK failed with error code: '
                f'{response.error_code.val}'
            )

            return None

        return response.solution

    # --------------------------------------------------
    # INTERPOLATE BETWEEN TWO DRAWING POINTS
    # --------------------------------------------------

    def interpolate_points(self, start, end, max_distance=1.0):

        dx = end[0] - start[0]

        dy = end[1] - start[1]

        distance = (dx**2 + dy**2)**0.5

        number_of_steps = max(
            1,
            int(distance / max_distance) + 1
        )

        points = []

        for i in range(1, number_of_steps + 1):

            ratio = i / number_of_steps

            x = start[0] + dx * ratio

            y = start[1] + dy * ratio

            points.append((x, y))

        return points

    # --------------------------------------------------
    # BUILD IK-BASED DRAWING TRAJECTORY
    # --------------------------------------------------

    def build_ik_trajectory(self, strokes, start_pose):

        self.get_logger().info(
            'Building drawing trajectory using sequential IK...'
        )

        if not self.ik_client.wait_for_service(timeout_sec=10.0):

            self.get_logger().error(
                'IK service /compute_ik is not available!'
            )

            return None

        start_x = start_pose.position.x

        start_y = start_pose.position.y

        start_z = start_pose.position.z

        orientation = start_pose.orientation

        pen_lift = 0.005

        # TCP heights: pen on the paper / pen lifted above the paper
        draw_z = self.paper_z_m

        lift_z = self.paper_z_m + pen_lift

        self.planned_targets = []

        self.get_logger().info(
            f'Paper height (TCP z): {draw_z * 1000.0:.1f} mm'
        )

        # Joint order used by arm_controller
        joint_names = [
            'rotating_base_joint',
            'shoulder_joint',
            'forearm_joint',
            'gripper_joint'
        ]

        self.planned_joint_names = joint_names

        # ----------------------------------------------
        # WAIT FOR CURRENT JOINT STATES
        # ----------------------------------------------

        if self.current_joint_state is None:

            self.get_logger().info(
                'Waiting for current joint states...'
            )

            start_wait = time.time()

            while self.current_joint_state is None:

                rclpy.spin_once(
                    self,
                    timeout_sec=0.1
                )

                if time.time() - start_wait > 10.0:

                    self.get_logger().error(
                        'Could not receive joint states.'
                    )

                    return None

        # Save the actual current joint state
        current_joint_state = self.current_joint_state

        # Use actual robot state as IK seed
        seed_state = RobotState()

        seed_state.joint_state = current_joint_state

        seed_state.is_diff = False

        current_positions = dict(
            zip(
                current_joint_state.name,
                current_joint_state.position
            )
        )

        # Check that all arm joints are available
        if not all(
            name in current_positions
            for name in joint_names
        ):

            self.get_logger().error(
                'Current joint states are missing arm joints.'
            )

            return None

        # ----------------------------------------------
        # CREATE JOINT TRAJECTORY
        # ----------------------------------------------

        trajectory = JointTrajectory()

        trajectory.joint_names = joint_names

        # Add actual current robot position as first point
        initial_point = JointTrajectoryPoint()

        initial_point.positions = [
            current_positions[name]
            for name in joint_names
        ]

        initial_point.time_from_start = Duration(
            sec=0,
            nanosec=0
        )

        trajectory.points.append(initial_point)

        # Every trajectory point is remembered with a flag that says if
        # the pen is drawing there (the start point is not a drawing point)
        self.planned_points = [(initial_point.positions, False)]

        current_xy = (0.0, 0.0)

        elapsed_time = 0.0

        # Remember the last joint values that IK solved
        last_good_positions = None

        # Generate ordered drawing actions
        actions = build_execution_sequence(strokes)

        # First action: lower the TCP straight down from its start height
        # to just above the paper (the letter origin is right below it).
        approach_heights = []

        height = start_z - APPROACH_STEP_M

        while height > lift_z:

            approach_heights.append(height)

            height -= APPROACH_STEP_M

        approach_heights.append(lift_z)

        actions.insert(0, {
            'action': 'APPROACH',
            'heights': approach_heights
        })

        # ----------------------------------------------
        # PROCESS DRAWING ACTIONS
        # ----------------------------------------------

        for action_index, action in enumerate(actions):

            action_type = action['action']

            target_points = []

            # APPROACH
            if action_type == 'APPROACH':

                for approach_z in action['heights']:

                    target_points.append((
                        0.0,
                        0.0,
                        approach_z
                    ))

            # MOVE TO START
            elif action_type == 'MOVE_TO_START':

                current_xy = action['point']

                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    lift_z
                ))

            # PEN DOWN
            elif action_type == 'PEN_DOWN':

                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    draw_z
                ))

            # DRAW
            elif action_type == 'DRAW':

                for point in action['points']:

                    dense_points = self.interpolate_points(
                        current_xy,
                        point,
                        max_distance=1.0
                    )

                    for x_mm, y_mm in dense_points:

                        target_points.append((
                            x_mm,
                            y_mm,
                            draw_z
                        ))

                    current_xy = point

            # PEN UP
            elif action_type == 'PEN_UP':

                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    lift_z
                ))

            self.get_logger().info(
                f'Processing action {action_index + 1}/'
                f'{len(actions)}: {action_type}'
            )

            # ------------------------------------------
            # CALCULATE IK FOR EACH TARGET POINT
            # ------------------------------------------

            for x_mm, y_mm, target_z in target_points:

                target_pose = Pose()

                # Letter "up" (y) points away from the base (-X) and
                # letter "right" (x) points to the robot's right (+Y)
                target_pose.position.x = (
                    start_x - y_mm / 1000.0
                )

                target_pose.position.y = (
                    start_y + x_mm / 1000.0
                )

                target_pose.position.z = target_z

                target_pose.orientation = orientation

                solution = self.calculate_ik(
                    target_pose,
                    seed_state
                )

                if solution is None:

                    self.get_logger().error(
                        f'IK FAILED during action: {action_type}'
                    )

                    self.get_logger().error(
                        f'Letter coordinates: '
                        f'x={x_mm:.2f} mm, '
                        f'y={y_mm:.2f} mm'
                    )

                    self.get_logger().error(
                        f'Base target position: '
                        f'x={target_pose.position.x:.4f}, '
                        f'y={target_pose.position.y:.4f}, '
                        f'z={target_pose.position.z:.4f}'
                    )

                    self.get_logger().error(
                        'IK returned no solution for this target.'
                    )

                    # Print the joint values of the
                    # last point that IK solved before the failure
                    if last_good_positions is not None:

                        self.get_logger().error(
                            'Last successful joint values (rad): '
                            + ', '.join(
                                f'{name}={value:.4f}'
                                for name, value in zip(
                                    joint_names,
                                    last_good_positions
                                )
                            )
                        )

                    return None

                joint_state = solution.joint_state

                positions_by_name = dict(
                    zip(
                        joint_state.name,
                        joint_state.position
                    )
                )

                if not all(
                    name in positions_by_name
                    for name in joint_names
                ):

                    self.get_logger().error(
                        'IK solution is missing one or more arm joints.'
                    )

                    return None

                trajectory_point = JointTrajectoryPoint()

                trajectory_point.positions = [
                    keep_inside_limits(name, positions_by_name[name])
                    for name in joint_names
                ]

                # Time between trajectory points
                elapsed_time += 0.15

                trajectory_point.time_from_start = Duration(
                    sec=int(elapsed_time),
                    nanosec=int(
                        (elapsed_time % 1.0) * 1_000_000_000
                    )
                )

                trajectory.points.append(trajectory_point)

                self.planned_points.append((
                    trajectory_point.positions,
                    action_type == 'DRAW'
                ))

                if action_type == 'DRAW':

                    self.planned_targets.append((
                        target_pose.position.x,
                        target_pose.position.y,
                        target_pose.position.z
                    ))

                # Save this point as the last good one
                last_good_positions = trajectory_point.positions

                if (
                    action_type != 'DRAW'
                    or len(trajectory.points) % 10 == 0
                ):

                    self.get_logger().info(
                        f'[{action_type}] '
                        f'x={x_mm:.1f} y={y_mm:.1f} mm -> '
                        + ', '.join(
                            f'{name}={value:.3f}'
                            for name, value in zip(
                                joint_names,
                                trajectory_point.positions
                            )
                        )
                    )

                # Use previous IK solution as next seed
                seed_state = solution

        # ----------------------------------------------
        # CHECK GENERATED TRAJECTORY
        # ----------------------------------------------

        if not trajectory.points:

            self.get_logger().error(
                'No trajectory points were generated.'
            )

            return None

        self.get_logger().info(
            f'IK trajectory generated successfully: '
            f'{len(trajectory.points)} points.'
        )

        return trajectory

    # --------------------------------------------------
    # MOVE ARM TO INITIAL POSITION
    # --------------------------------------------------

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
            'rotating_base_joint': 0.20,
            'shoulder_joint': 0.0,
            'forearm_joint': 1.047197,
            'gripper_joint': 1.57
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

        result = wrapped_result.result

        if result.error_code.val == 1:
            self.get_logger().info('Movement completed successfully!')
            return True

        self.get_logger().error(
            f'Movement failed. MoveIt error code: {result.error_code.val}'
        )

        return False

    # --------------------------------------------------
    # OLD CARTESIAN DIAGNOSTIC
    # --------------------------------------------------

    def test_cartesian_axes(self):

        self.get_logger().info(
            'Starting Y-axis IK joint diagnostic (5 mm)...'
        )

        start_time = time.monotonic()

        while not self.tf_buffer.can_transform(
            'base_link',
            'tcp_link',
            rclpy.time.Time()
        ):

            if time.monotonic() - start_time > 10.0:

                self.get_logger().error(
                    'TCP transform not available!'
                )

                return

            rclpy.spin_once(
                self,
                timeout_sec=0.1
            )

        transform = self.tf_buffer.lookup_transform(
            'base_link',
            'tcp_link',
            rclpy.time.Time()
        )

        start_x = transform.transform.translation.x

        start_y = transform.transform.translation.y

        start_z = transform.transform.translation.z

        orientation = transform.transform.rotation

        self.get_logger().info(
            f'Start TCP position: '
            f'x={start_x:.4f}, '
            f'y={start_y:.4f}, '
            f'z={start_z:.4f}'
        )

        tests = [
            ('Y_POSITIVE', 0.005),
            ('Y_NEGATIVE', -0.005)
        ]

        for direction, dy in tests:

            request = GetCartesianPath.Request()

            request.start_state.is_diff = True

            request.header.frame_id = 'base_link'

            request.header.stamp = (
                self.get_clock().now().to_msg()
            )

            request.group_name = 'arm'

            request.link_name = 'tcp_link'

            request.max_step = 0.00025

            request.jump_threshold = 0.0

            request.prismatic_jump_threshold = 0.0

            request.revolute_jump_threshold = 0.0

            request.avoid_collisions = False

            request.max_velocity_scaling_factor = 0.1

            request.max_acceleration_scaling_factor = 0.1

            waypoint = Pose()

            waypoint.position.x = start_x

            waypoint.position.y = start_y + dy

            waypoint.position.z = start_z

            waypoint.orientation = orientation

            request.waypoints.append(waypoint)

            self.get_logger().info(
                f'Testing {direction}, '
                f'target Y={start_y + dy:.4f}'
            )

            future = self.cartesian_client.call_async(
                request
            )

            rclpy.spin_until_future_complete(
                self,
                future
            )

            response = future.result()

            if response is None:

                self.get_logger().error(
                    f'{direction}: Cartesian service failed!'
                )

                continue

            self.get_logger().info(
                f'{direction}: '
                f'fraction={response.fraction:.3f}, '
                f'points={len(response.solution.joint_trajectory.points)}'
            )

            trajectory = response.solution.joint_trajectory

            if trajectory.points:

                last_point = trajectory.points[-1]

                self.get_logger().info(
                    f'{direction}: Last reachable joint positions:'
                )

                for name, position in zip(
                    trajectory.joint_names,
                    last_point.positions
                ):

                    self.get_logger().info(
                        f'  {name}: {position:.5f} rad'
                    )

            else:

                self.get_logger().warning(
                    f'{direction}: No valid trajectory points returned.'
                )

        self.get_logger().info(
            'Y-axis IK joint diagnostic completed.'
        )

    # --------------------------------------------------
    # PLAN LETTER
    # --------------------------------------------------

    def plan_letter(self, letter):

        self.get_logger().info(
            f'Preparing IK-based drawing for letter: {letter}'
        )

        try:

            strokes = get_letter_strokes(
                letter,
                width=LETTER_WIDTH_MM,
                height=LETTER_HEIGHT_MM
            )

            self.get_logger().info(
                f'Letter dimensions: '
                f'{LETTER_WIDTH_MM} x {LETTER_HEIGHT_MM} mm'
            )

        except ValueError as error:

            self.get_logger().error(str(error))

            return

        self.get_logger().info(
            'Waiting for current TCP transform...'
        )

        start_time = time.monotonic()

        while not self.tf_buffer.can_transform(
            'base_link',
            'tcp_link',
            rclpy.time.Time()
        ):

            if time.monotonic() - start_time > 10.0:

                self.get_logger().error(
                    'TCP transform not available!'
                )

                return

            rclpy.spin_once(
                self,
                timeout_sec=0.1
            )

        transform = self.tf_buffer.lookup_transform(
            'base_link',
            'tcp_link',
            rclpy.time.Time()
        )

        start_pose = Pose()

        start_pose.position.x = (
            transform.transform.translation.x
        )

        start_pose.position.y = (
            transform.transform.translation.y
        )

        start_pose.position.z = (
            transform.transform.translation.z
        )

        start_pose.orientation = (
            transform.transform.rotation
        )

        self.get_logger().info(
            f'Start TCP: '
            f'x={start_pose.position.x:.4f}, '
            f'y={start_pose.position.y:.4f}, '
            f'z={start_pose.position.z:.4f}'
        )

        # Calculate the complete trajectory before execution
        trajectory = self.build_ik_trajectory(
            strokes,
            start_pose
        )

        if trajectory is None:

            self.get_logger().error(
                'Drawing cancelled because trajectory '
                'generation was incomplete.'
            )

            return

        self.get_logger().info(
            f'Letter {letter} trajectory is ready.'
        )

        self.execute_cartesian_trajectory(
            trajectory
        )

    # --------------------------------------------------
    # EXECUTE TRAJECTORY
    # --------------------------------------------------

    def execute_cartesian_trajectory(self, trajectory):

        self.get_logger().info(
            'Waiting for ExecuteTrajectory action server...'
        )

        if not self.execute_client.wait_for_server(
            timeout_sec=10.0
        ):

            self.get_logger().error(
                'ExecuteTrajectory action server not available!'
            )

            return

        goal = ExecuteTrajectory.Goal()

        robot_trajectory = RobotTrajectory()

        robot_trajectory.joint_trajectory = trajectory

        goal.trajectory = robot_trajectory

        self.get_logger().info(
            'Sending IK-based trajectory for execution...'
        )

        self.start_tcp_tracking()

        future = self.execute_client.send_goal_async(
            goal
        )

        rclpy.spin_until_future_complete(
            self,
            future
        )

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:

            self.stop_tcp_tracking()

            self.get_logger().error(
                'Trajectory execution rejected!'
            )

            return

        self.get_logger().info(
            'Trajectory accepted. Waiting for execution...'
        )

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future
        )

        result = result_future.result().result
        self.stop_tcp_tracking()

        if result.error_code.val == 1:

            self.get_logger().info(
                'Drawing trajectory executed successfully!'
            )

        else:

            self.get_logger().error(
                f'Trajectory execution failed. '
                f'MoveIt error code: {result.error_code.val}'
            )


# ------------------------------------------------------
# MANUAL INPUT THREAD
# ------------------------------------------------------

def manual_input_thread(command_queue):

    while True:
        try:
            letter = input(
                "Enter a letter (M, J, O, A, K), "
                "or q to quit: "
            ).strip().upper()

        except EOFError:
            command_queue.put(('quit', None))
            return

        if letter in ('Q', 'QUIT', 'EXIT'):
            command_queue.put(('quit', None))
            return

        command_queue.put(('manual', letter))


# ------------------------------------------------------
# MAIN
# ------------------------------------------------------

def main(args=None):

    rclpy.init(args=args)

    node = TrajectoryDrawer()

    # Read terminal input in a separate thread.
    # The main thread remains responsible for ROS callbacks.
    input_thread = threading.Thread(
        target=manual_input_thread,
        args=(node.command_queue,),
        daemon=True
    )
    input_thread.start()

    try:
        while rclpy.ok():

            # Process ROS callbacks, including Face Recognition.
            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

            try:
                source, letter = node.command_queue.get_nowait()
            except queue.Empty:
                continue

            if source == 'quit':
                break

            if letter not in SUPPORTED_LETTERS:
                print(
                    f"Invalid letter: {letter}. "
                    "Supported letters: M, J, O, A, K"
                )
                continue

            node.get_logger().info(
                f'Starting letter {letter} from {source}'
            )

            if node.move_arm():
                node.plan_letter(letter)
            else:
                node.get_logger().error(
                    'Drawing cancelled because initial movement failed.'
                )

            print("\nReady for the next letter.")

    except KeyboardInterrupt:
        print("\\nDrawing interrupted.")

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
