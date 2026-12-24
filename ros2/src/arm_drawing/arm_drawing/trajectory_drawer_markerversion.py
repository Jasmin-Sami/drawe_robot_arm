#!/usr/bin/env python3

# ======================================================
# IMPORTS
# ======================================================

# ROS 2 main library
import rclpy

# Queue: transfers commands safely between threads
import queue

# Threading: allows manual keyboard input while ROS callbacks run
import threading

# Time utilities
import time

# ROS 2 node and action clients
from rclpy.node import Node
from rclpy.action import ActionClient

# Current robot joint positions
from sensor_msgs.msg import JointState

# Messages used by Computer Vision
from std_msgs.msg import String, Float64, Bool

# Robot poses and positions
from geometry_msgs.msg import Pose, PoseStamped, Point

# MoveIt actions
from moveit_msgs.action import MoveGroup, ExecuteTrajectory

# MoveIt messages
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    RobotState,
    RobotTrajectory
)

# MoveIt service for inverse kinematics
from moveit_msgs.srv import GetPositionIK

# Joint trajectory messages
from trajectory_msgs.msg import (
    JointTrajectory,
    JointTrajectoryPoint
)

# ROS duration message
from builtin_interfaces.msg import Duration

# TF2: gets the actual TCP position from the robot transforms
from tf2_ros import Buffer, TransformListener

# RViz marker message
from visualization_msgs.msg import Marker

# Functions that generate the letter shapes and drawing actions
from arm_drawing.letter_paths import (
    get_letter_strokes,
    build_execution_sequence
)

import math
# ======================================================
# CONFIGURATION
# ======================================================

# Letter dimensions in millimeters
LETTER_WIDTH_MM = 100.0
LETTER_HEIGHT_MM = 60.0

START_X_M = -0.150
START_Y_M = -0.030

# TCP height when the pen touches the paper.
# This value is measured relative to base_link, in meters.
# It is a default value until a new value arrives from Computer Vision.
PAPER_Z_M = 0.088


# Letters supported by the drawing system
SUPPORTED_LETTERS = ['M', 'J', 'O', 'A', 'K']

# Vertical movement step when approaching the paper
APPROACH_STEP_M = 0.005

# Maximum difference between TCP height and paper height
# that is accepted as pen-down.
PEN_DOWN_Z_TOLERANCE_M = 0.0

# Joint limits in radians.
# The robot is kept slightly inside the actual joint limits.
JOINT_LIMITS = {
    'rotating_base_joint': (-1.5708, 1.5708), # Base servo turned out to be 180 deg servo (I tried it) ☹️
    'shoulder_joint': (-1.5708, 1.5708),
    'forearm_joint': (-1.5708, 1.5708),
    'gripper_joint': (-1.5708, 1.5708)
}

# Small safety margin from joint limits
JOINT_LIMIT_MARGIN = 0.001


# ======================================================
# JOINT LIMIT HELPER
# ======================================================

def keep_inside_limits(joint_name, value):
    """
    Keep a joint position inside its allowed limits.

    Args:
        joint_name: Name of the robot joint.
        value: Requested joint position in radians.

    Returns:
        A safe joint position slightly inside the limits.
    """

    lower, upper = JOINT_LIMITS[joint_name]

    return min(
        max(value, lower + JOINT_LIMIT_MARGIN),
        upper - JOINT_LIMIT_MARGIN
    )


# ======================================================
# MAIN DRAWING NODE
# ======================================================

class TrajectoryDrawer(Node):

    def __init__(self):

        super().__init__('trajectory_drawer')

        # --------------------------------------------------
        # COMMAND QUEUE
        # --------------------------------------------------

        # Manual and Computer Vision commands are stored here.
        # The main ROS loop reads commands from this queue.
        self.command_queue = queue.Queue()

        # --------------------------------------------------
        # COMPUTER VISION SUBSCRIBERS
        # --------------------------------------------------

        # Receive recognized letters from Face Recognition.
        # Expected message:
        # Topic: /face_id/letter
        # Type: std_msgs/String
        self.letter_sub = self.create_subscription(
            String,
            '/face_id/letter',
            self.letter_callback,
            10
        )

        self.get_logger().info(
            'Listening for recognized letters on /face_id/letter'
        )

        # Receive the paper height from Computer Vision.
        # Expected message:
        # Topic: /vision/paper_z
        # Type: std_msgs/Float64
        # Unit: meters, relative to base_link.
        self.paper_z_sub = self.create_subscription(
            Float64,
            '/hand_controller/paper_z',
            self.paper_z_callback,
            10
        )

        self.get_logger().info(
            'Listening for paper height on /vision/paper_z'
        )

        # --------------------------------------------------
        # MOVEIT ACTION CLIENTS
        # --------------------------------------------------

        # Used to move the robot to its initial position.
        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )

        # Used to execute the generated joint trajectory.
        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            '/execute_trajectory'
        )

        # --------------------------------------------------
        # TF2
        # --------------------------------------------------

        # TF2 provides the actual position of tcp_link.
        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # --------------------------------------------------
        # INVERSE KINEMATICS CLIENT
        # --------------------------------------------------

        # MoveIt calculates the joint positions required
        # to reach a requested TCP pose.
        self.ik_client = self.create_client(
            GetPositionIK,
            '/compute_ik'
        )

        # --------------------------------------------------
        # JOINT STATES
        # --------------------------------------------------

        # Stores the latest robot joint positions.
        self.current_joint_state = None

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # --------------------------------------------------
        # TCP PATH VISUALIZATION
        # --------------------------------------------------

        # Publishes the actual TCP path to RViz.
        self.path_publisher = self.create_publisher(
            Marker,
            '/tcp_path',
            10
        )
        
        self.drawing_complete_pub = self.create_publisher(
            Bool,
            '/drawer/drawing_complete',
            10
        )

        # True while the trajectory is being executed.
        self.path_tracking_active = False

        # Stores the actual drawing strokes.
        # Each stroke is a separate list of TCP points.
        self.path_strokes = []

        # Tracks whether the pen is currently touching the paper.
        self.pen_is_down = False

        # Stores the lowest TCP height reached during drawing.
        self.lowest_tcp_z = None

        # Stores the planned TCP positions for comparison
        # with the actual path after execution.
        self.planned_targets = []

        # --------------------------------------------------
        # PAPER HEIGHT
        # --------------------------------------------------

        # Default paper height.
        # It can be updated through /vision/paper_z.
        self.paper_z_m = PAPER_Z_M

        # --------------------------------------------------
        # TCP TRACKING TIMER
        # --------------------------------------------------

        # Sample the actual TCP position approximately 30 times/second.
        self.path_timer = self.create_timer(
            0.033,
            self.track_tcp_path
        )
        
        # State subscriber & variable
        self.state_subscription = self.create_subscription(String, '/task/state', self.task_change_callback, 10)
        self.state = None
        
    def task_change_callback(self, msg):
        self.state = msg.data   # Get status from task coordinator

    # ======================================================
    # COMPUTER VISION CALLBACKS
    # ======================================================

    def letter_callback(self, msg):
        """
        Receive a recognized letter from Computer Vision.

        The received letter is checked and then added to the
        command queue so the main loop can process it.
        """

        letter = msg.data.strip().upper()

        # Ignore unsupported letters
        if letter not in SUPPORTED_LETTERS:

            self.get_logger().warning(
                f'Unsupported CV letter received: {letter}'
            )

            return

        # Add the CV command to the queue
        self.command_queue.put(('vision', letter))

        self.get_logger().info(
            f'Face ID received and queued: {letter}'
        )

    def paper_z_callback(self, msg):
        """
        Receive the paper height from Computer Vision.

        The value must be:
        - Positive
        - Finite
        - Expressed in meters
        """

        new_z = msg.data

        # Reject invalid values
        if not math.isfinite(new_z):
            self.get_logger().warning(
                f'Invalid paper Z received: {new_z}'
            )

            return

        # Update the paper height used by the drawing algorithm
        self.paper_z_m = new_z

        self.get_logger().info(
            f'Paper Z updated: {self.paper_z_m:.4f} m '
            f'({self.paper_z_m * 1000.0:.1f} mm)'
        )

    # ======================================================
    # TCP PATH VISUALIZATION
    # ======================================================

    def publish_tcp_path(self):
        """
        Publish the actual drawing path as an RViz Marker.

        LINE_LIST is used instead of LINE_STRIP because each
        stroke must be independent.

        This prevents RViz from drawing unwanted lines
        between separate strokes of letters such as K and A.
        """

        marker = Marker()

        # Coordinate frame used for all recorded points
        marker.header.frame_id = 'base_link'

        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'tcp_actual_path'
        marker.id = 0

        # Each pair of points creates one separate line segment
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD

        # Marker orientation
        marker.pose.orientation.w = 1.0

        # Line thickness
        marker.scale.x = 0.0015

        # Marker color
        marker.color.r = 0.0
        marker.color.g = 0.7
        marker.color.b = 1.0
        marker.color.a = 1.0

        # Add line segments from each stroke independently
        for stroke in self.path_strokes:

            for first, second in zip(stroke[:-1], stroke[1:]):

                marker.points.append(first)
                marker.points.append(second)

        self.path_publisher.publish(marker)

    def track_tcp_path(self):
        """
        Track the actual TCP position during trajectory execution.

        The pen-down state is estimated using the TCP height:
        if TCP Z is close enough to the paper height, the pen
        is considered to be touching the paper.

        Only pen-down points are recorded.
        """

        # Do not record anything outside trajectory execution
        if not self.path_tracking_active:
            return

        try:

            # Get the current transform from base_link to tcp_link
            transform = self.tf_buffer.lookup_transform(
                'base_link',
                'tcp_link',
                rclpy.time.Time()
            )

            # Create a point containing the actual TCP position
            point = Point()

            point.x = transform.transform.translation.x
            point.y = transform.transform.translation.y
            point.z = transform.transform.translation.z

            # Keep track of the lowest TCP height
            if (
                self.lowest_tcp_z is None
                or point.z < self.lowest_tcp_z
            ):

                self.lowest_tcp_z = point.z

            # Check whether the TCP is close to paper height
            pen_down = (
                abs(point.z - self.paper_z_m)
                <= PEN_DOWN_Z_TOLERANCE_M
            )

            if pen_down:

                # Start a new stroke when the pen touches
                # the paper after being lifted.
                if not self.pen_is_down:

                    self.path_strokes.append([])

                # Store the current TCP point
                self.path_strokes[-1].append(point)

                # Update RViz visualization
                self.publish_tcp_path()

            # Save the current pen state
            self.pen_is_down = pen_down

        except Exception as error:

            self.get_logger().warning(
                f'Could not track TCP: {error}'
            )

    def start_tcp_tracking(self):
        """
        Prepare path tracking before executing a new letter.

        The previous marker is deleted so each letter has
        its own path visualization.
        """

        self.path_strokes = []
        self.pen_is_down = False
        self.lowest_tcp_z = None

        # Delete the previous marker from RViz
        marker = Marker()

        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'tcp_actual_path'
        marker.id = 0

        marker.action = Marker.DELETE

        self.path_publisher.publish(marker)

        # Start recording the new trajectory
        self.path_tracking_active = True

        self.get_logger().info(
            'TCP path tracking started.'
        )

    def stop_tcp_tracking(self):
        """
        Stop recording the TCP path and calculate drawing statistics.

        The function reports:
        - Number of separate strokes
        - Number of recorded points
        - Lowest TCP height
        - Difference between actual and planned paths
        """

        self.path_tracking_active = False

        # Publish the final recorded path
        self.publish_tcp_path()

        # Count all recorded TCP points
        recorded_points = sum(
            len(stroke) for stroke in self.path_strokes
        )

        # Convert lowest TCP height to millimeters
        lowest_z_mm = None

        if self.lowest_tcp_z is not None:

            lowest_z_mm = self.lowest_tcp_z * 1000.0

        self.get_logger().info(
            f'TCP path tracking stopped. '
            f'Strokes: {len(self.path_strokes)}, '
            f'recorded points: {recorded_points}, '
            f'lowest TCP z reached: {lowest_z_mm:.1f} mm'
        )

        # Compare actual recorded points with the planned targets.
        # The nearest planned point is used for each actual point.
        errors = []

        if self.planned_targets:

            for stroke in self.path_strokes:

                for point in stroke:

                    distance = min(
                        (
                            (point.x - x) ** 2
                            + (point.y - y) ** 2
                            + (point.z - z) ** 2
                        ) ** 0.5
                        for x, y, z in self.planned_targets
                    )

                    # Convert distance from meters to millimeters
                    errors.append(distance * 1000.0)

        # Print the shape error if points were recorded
        if errors:

            self.get_logger().info(
                f'Shape error vs plan: '
                f'mean {sum(errors) / len(errors):.1f} mm, '
                f'max {max(errors):.1f} mm'
            )

    # ======================================================
    # JOINT STATE CALLBACK
    # ======================================================

    def joint_state_callback(self, msg):
        """
        Store the latest joint state message.

        This message is later used as the initial IK seed
        and as the starting point of the generated trajectory.
        """

        self.current_joint_state = msg

    # ======================================================
    # INVERSE KINEMATICS
    # ======================================================

    def calculate_ik(self, pose, seed_state):
        """
        Ask MoveIt to calculate the joint positions required
        to reach a requested TCP pose.

        Args:
            pose: Target TCP pose.
            seed_state: Initial robot state used by the IK solver.

        Returns:
            RobotState containing the IK solution,
            or None if the calculation fails.
        """

        request = GetPositionIK.Request()

        # MoveIt planning group
        request.ik_request.group_name = 'arm'

        # The end-effector link whose pose we want to calculate
        request.ik_request.ik_link_name = 'tcp_link'

        # Target pose and reference frame
        request.ik_request.pose_stamped = PoseStamped()

        request.ik_request.pose_stamped.header.frame_id = 'base_link'

        request.ik_request.pose_stamped.header.stamp = (
            self.get_clock().now().to_msg()
        )

        request.ik_request.pose_stamped.pose = pose

        # Use the previous solution as the next IK starting point
        request.ik_request.robot_state = seed_state

        # Collision checking is disabled for this IK request
        request.ik_request.avoid_collisions = False

        # Maximum time allowed for IK calculation
        request.ik_request.timeout = Duration(
            sec=1,
            nanosec=0
        )

        # Send the IK request
        future = self.ik_client.call_async(request)

        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response is None:

            self.get_logger().error(
                'IK service call failed.'
            )

            return None

        # MoveIt error code 1 means success
        if response.error_code.val != 1:

            self.get_logger().error(
                f'IK failed with error code: '
                f'{response.error_code.val}'
            )

            return None

        return response.solution

    # ======================================================
    # INTERPOLATION
    # ======================================================

    def interpolate_points(self, start, end, max_distance=1.0):
        """
        Generate intermediate points between two letter coordinates.

        This makes the drawing path smoother by preventing
        large jumps between consecutive drawing points.

        Args:
            start: Starting (x, y) coordinate in millimeters.
            end: Ending (x, y) coordinate in millimeters.
            max_distance: Maximum spacing between points in mm.

        Returns:
            List of intermediate (x, y) points.
        """

        dx = end[0] - start[0]
        dy = end[1] - start[1]

        distance = (dx**2 + dy**2)**0.5

        # Calculate the number of interpolation steps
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

    # ======================================================
    # BUILD IK-BASED DRAWING TRAJECTORY
    # ======================================================

    def build_ik_trajectory(self, strokes, start_pose):
        """
        Convert the requested letter strokes into a joint trajectory.

        The function:
        1. Reads the current robot state.
        2. Creates an initial trajectory point.
        3. Generates approach, move, pen-down, draw and pen-up actions.
        4. Calculates IK for every target point.
        5. Builds the final joint trajectory.

        Args:
            strokes: Letter strokes generated by letter_paths.py.
            start_pose: Current TCP pose.

        Returns:
            JointTrajectory, or None if trajectory generation fails.
        """

        self.get_logger().info(
            'Building drawing trajectory using sequential IK...'
        )

        # Make sure the IK service is available
        if not self.ik_client.wait_for_service(timeout_sec=10.0):

            self.get_logger().error(
                'IK service /compute_ik is not available!'
            )

            return None

        # Current TCP position
        start_x = start_pose.position.x
        start_y = start_pose.position.y
        start_z = start_pose.position.z

        # Keep the same TCP orientation throughout drawing
        orientation = start_pose.orientation

        # Height used to lift the pen between separate strokes
        pen_lift = 0.08

        # TCP heights when drawing and when the pen is lifted
        draw_z = self.paper_z_m
        lift_z = self.paper_z_m + pen_lift

        # Reset planned target positions for the new letter
        self.planned_targets = []

        self.get_logger().info(
            f'Paper height (TCP z): {draw_z * 1000.0:.1f} mm'
        )

        # Joint order expected by arm_controller
        joint_names = [
            'rotating_base_joint',
            'shoulder_joint',
            'forearm_joint',
            'gripper_joint'
        ]

        # --------------------------------------------------
        # WAIT FOR CURRENT JOINT STATES
        # --------------------------------------------------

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

        # Save the latest actual robot state
        current_joint_state = self.current_joint_state

        # Create a MoveIt RobotState for IK
        seed_state = RobotState()

        seed_state.joint_state = current_joint_state
        seed_state.is_diff = False

        # Convert joint state message into a dictionary
        current_positions = dict(
            zip(
                current_joint_state.name,
                current_joint_state.position
            )
        )

        # Make sure all required arm joints are available
        if not all(
            name in current_positions
            for name in joint_names
        ):

            self.get_logger().error(
                'Current joint states are missing arm joints.'
            )

            return None

        # --------------------------------------------------
        # CREATE JOINT TRAJECTORY
        # --------------------------------------------------

        trajectory = JointTrajectory()

        trajectory.joint_names = joint_names

        # First point is the robot's actual current position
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

        # Letter coordinates start at the origin
        current_xy = (0.0, 0.0)

        # Time assigned to trajectory points
        elapsed_time = 0.0

        # Store the latest successful IK solution.
        # This helps diagnose the point where IK fails.
        last_good_positions = None

        # Convert the letter strokes into ordered actions.
        # These actions include moving to a stroke, lowering the pen,
        # drawing, and lifting the pen.
        actions = build_execution_sequence(strokes)

        # --------------------------------------------------
        # ADD INITIAL APPROACH ACTION
        # --------------------------------------------------

        # Move the TCP vertically toward the paper.
        # The pen is kept above the paper during this movement.
        approach_heights = []

        height = start_z - APPROACH_STEP_M

        while height > lift_z:

            approach_heights.append(height)

            height -= APPROACH_STEP_M

        # Finish the approach at the lifted pen height
        approach_heights.append(lift_z)

        # Add the approach action before the letter actions
        actions.insert(0, {
            'action': 'APPROACH',
            'heights': approach_heights
        })

        # --------------------------------------------------
        # PROCESS DRAWING ACTIONS
        # --------------------------------------------------

        for action_index, action in enumerate(actions):

            action_type = action['action']

            target_points = []

            # ----------------------------------------------
            # APPROACH
            # ----------------------------------------------

            if action_type == 'APPROACH':

                # Move vertically above the paper
                for approach_z in action['heights']:

                    target_points.append((
                        0.0,
                        0.0,
                        approach_z
                    ))

            # ----------------------------------------------
            # MOVE TO START OF A STROKE
            # ----------------------------------------------

            elif action_type == 'MOVE_TO_START':

                current_xy = action['point']

                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    lift_z
                ))

            # ----------------------------------------------
            # LOWER THE PEN
            # ----------------------------------------------

            elif action_type == 'PEN_DOWN':

                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    draw_z
                ))

            # ----------------------------------------------
            # DRAW THE STROKE
            # ----------------------------------------------

            elif action_type == 'DRAW':

                for point in action['points']:

                    # Add intermediate points for smoother motion
                    dense_points = self.interpolate_points(
                        current_xy,
                        point,
                        max_distance=2.5
                    )

                    # Every point in this action is at paper height
                    for x_mm, y_mm in dense_points:

                        target_points.append((
                            x_mm,
                            y_mm,
                            draw_z
                        ))

                    current_xy = point

            # ----------------------------------------------
            # LIFT THE PEN
            # ----------------------------------------------

            elif action_type == 'PEN_UP':

                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    lift_z
                ))

            # Log the action currently being processed
            self.get_logger().info(
                f'Processing action {action_index + 1}/'
                f'{len(actions)}: {action_type}'
            )

            # --------------------------------------------------
            # CALCULATE IK FOR EVERY TARGET POINT
            # --------------------------------------------------

            # Tune these two constants small and work upward
            RADIAL_SCALE = 0.0     # boosts reach slightly as arm extends/swings out
            BASE_Y_LAG_BOOST = 0.0  # compensates base backlash pushing sideways (+Y)
            Z_TILT_SLOPE = 0.0   # Cmpensates for Z drift

            start_r = (start_x**2 + start_y**2) ** 0.5
            
            for x_mm, y_mm, target_z in target_points:

                target_pose = Pose()

                # Raw base-frame target before compensation
                raw_x = start_x - y_mm / 1000.0
                raw_y = start_y + x_mm / 1000.0

                # Extra radial distance compared to the start pose
                raw_r = (raw_x**2 + raw_y**2) ** 0.5
                delta_r = max(0.0, raw_r - start_r)
                
                # Compensate outward reach + sideways base lag
                target_x = raw_x - delta_r * RADIAL_SCALE
                target_y = raw_y + (x_mm / 1000.0) * BASE_Y_LAG_BOOST

                # Change in outward reach relative to start_x
                delta_r = abs(target_x) - abs(start_x)
                target_z_comp = target_z + (delta_r * Z_TILT_SLOPE)

                # Map letter coordinates to the robot base frame.
                # Letter vertical direction maps to negative X.
                # Letter horizontal direction maps to positive Y.
                target_pose.position.x = target_x
                target_pose.position.y = target_y
                target_pose.position.z = target_z_comp

                # Keep the same orientation as the initial TCP pose
                target_pose.orientation = orientation

                # Calculate the joint positions for this TCP pose
                solution = self.calculate_ik(
                    target_pose,
                    seed_state
                )

                # Stop if IK cannot reach the target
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

                    # Print the last successful joint solution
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

                # Convert the IK result to a dictionary
                joint_state = solution.joint_state

                positions_by_name = dict(
                    zip(
                        joint_state.name,
                        joint_state.position
                    )
                )

                # Verify that all required joints are included
                if not all(
                    name in positions_by_name
                    for name in joint_names
                ):

                    self.get_logger().error(
                        'IK solution is missing one or more arm joints.'
                    )

                    return None

                # Create a new trajectory point
                trajectory_point = JointTrajectoryPoint()

                # Apply joint limits before storing the solution
                trajectory_point.positions = [
                    keep_inside_limits(name, positions_by_name[name])
                    for name in joint_names
                ]

                # Assign time to this trajectory point
                max_speed_rad_s = 0.6  # tune slower (0.4) or faster (0.8) as needed
                if last_good_positions is None:
                    dt = 0.5  # gentle first step
                else:
                    max_delta = max(
                        abs(new_pos - old_pos)
                        for new_pos, old_pos in zip(trajectory_point.positions, last_good_positions)
                    )
                    dt = max(0.05, max_delta / max_speed_rad_s)

                elapsed_time += dt

                trajectory_point.time_from_start = Duration(
                    sec=int(elapsed_time),
                    nanosec=int(
                        (elapsed_time % 1.0) * 1_000_000_000
                    )
                )

                # Add the point to the final trajectory
                trajectory.points.append(trajectory_point)

                # Save the TCP target only for actual drawing points.
                # These targets are later used to calculate shape error.
                if action_type == 'DRAW':

                    self.planned_targets.append((
                        target_pose.position.x,
                        target_pose.position.y,
                        target_pose.position.z
                    ))

                # Save this solution for diagnostics and as the next seed
                last_good_positions = trajectory_point.positions

                # Print selected joint positions for debugging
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

                # Use the current IK solution as the seed
                # for the next IK calculation.
                seed_state = solution

        # --------------------------------------------------
        # CHECK THE GENERATED TRAJECTORY
        # --------------------------------------------------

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

    # ======================================================
    # MOVE ARM TO INITIAL POSITION
    # ======================================================

    def move_arm(self):
        """
        Move the robot to the predefined initial configuration.

        MoveIt plans and executes this movement before drawing starts.

        Returns:
            True if the movement succeeds, otherwise False.
        """

        self.get_logger().info('Waiting for MoveIt...')

        # Wait for the MoveGroup action server
        if not self.move_group_client.wait_for_server(timeout_sec=10.0):

            self.get_logger().error(
                'MoveIt action server not available!'
            )

            return False

        goal = MoveGroup.Goal()

        # Configure the planning request
        goal.request.group_name = 'arm'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0

        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1

        # Desired initial joint positions in radians
        joint_targets = {
            'rotating_base_joint': 0.0,
            'shoulder_joint': 0.0,
            'forearm_joint': 1.047197,
            'gripper_joint': 1.396
        }

        # Build joint constraints for MoveIt
        constraints = Constraints()

        for joint_name, target_position in joint_targets.items():

            joint_constraint = JointConstraint()

            joint_constraint.joint_name = joint_name
            joint_constraint.position = target_position

            joint_constraint.tolerance_above = 0.01
            joint_constraint.tolerance_below = 0.01

            joint_constraint.weight = 1.0

            constraints.joint_constraints.append(
                joint_constraint
            )

        goal.request.goal_constraints.append(constraints)

        # Plan and execute instead of returning a plan only
        goal.planning_options.plan_only = False

        self.get_logger().info(
            'Sending movement request to MoveIt...'
        )

        # Send the goal
        future = self.move_group_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:

            self.get_logger().error(
                'Movement request rejected!'
            )

            return False

        self.get_logger().info(
            'Goal accepted. Waiting for execution...'
        )

        # Wait for the movement result
        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        wrapped_result = result_future.result()

        if wrapped_result is None:

            self.get_logger().error(
                'No result received from MoveIt!'
            )

            return False

        result = wrapped_result.result

        # MoveIt error code 1 means success
        if result.error_code.val == 1:

            self.get_logger().info(
                'Movement completed successfully!'
            )
            return True

        self.get_logger().error(
            f'Movement failed. MoveIt error code: '
            f'{result.error_code.val}'
        )

        return False

    # ======================================================
    # PLAN A LETTER
    # ======================================================

    def plan_letter(self, letter):
        """
        Prepare and execute the requested letter.

        Steps:
        1. Generate letter strokes.
        2. Read the current TCP transform.
        3. Generate the complete IK trajectory.
        4. Execute the trajectory.
        """

        self.get_logger().info(
            f'Preparing IK-based drawing for letter: {letter}'
        )

        # Generate the letter geometry in millimeters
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

        # --------------------------------------------------
        # WAIT FOR THE TCP TRANSFORM
        # --------------------------------------------------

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

        # Read the actual TCP position
        transform = self.tf_buffer.lookup_transform(
            'base_link',
            'tcp_link',
            rclpy.time.Time()
        )

        # Convert the transform into a Pose message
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

        # --------------------------------------------------
        # GENERATE THE COMPLETE TRAJECTORY
        # --------------------------------------------------

        # Calculate all IK points before starting execution.
        # If IK fails, the incomplete trajectory is not executed.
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

        # Execute the generated joint trajectory
        self.execute_cartesian_trajectory(
            trajectory
        )

    # ======================================================
    # EXECUTE THE GENERATED TRAJECTORY
    # ======================================================

    def execute_cartesian_trajectory(self, trajectory):
        """
        Send the generated joint trajectory to MoveIt.

        TCP tracking starts immediately before execution
        and stops after the action returns.
        """

        self.get_logger().info(
            'Waiting for ExecuteTrajectory action server...'
        )

        # Check that the execution action server is available
        if not self.execute_client.wait_for_server(
            timeout_sec=10.0
        ):

            self.get_logger().error(
                'ExecuteTrajectory action server not available!'
            )

            return

        goal = ExecuteTrajectory.Goal()

        # Wrap the JointTrajectory inside RobotTrajectory
        robot_trajectory = RobotTrajectory()

        robot_trajectory.joint_trajectory = trajectory

        goal.trajectory = robot_trajectory

        self.get_logger().info(
            'Sending IK-based trajectory for execution...'
        )

        # Begin recording the actual TCP path
        self.start_tcp_tracking()

        # Send the execution goal
        future = self.execute_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            future
        )

        goal_handle = future.result()

        # Stop tracking if MoveIt rejects the trajectory
        if goal_handle is None or not goal_handle.accepted:

            self.stop_tcp_tracking()

            self.get_logger().error(
                'Trajectory execution rejected!'
            )

            return

        self.get_logger().info(
            'Trajectory accepted. Waiting for execution...'
        )

        # Wait for trajectory execution to finish
        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future
        )

        wrapped_result = result_future.result()

        # Stop tracking and publish the final path
        self.stop_tcp_tracking()

        if wrapped_result is None:

            self.get_logger().error(
                'No trajectory execution result received!'
            )

            return

        result = wrapped_result.result

        # Check the execution result
        if result.error_code.val == 1:

            self.get_logger().info(
                'Drawing trajectory executed successfully!'
            )

        else:

            self.get_logger().error(
                f'Trajectory execution failed. '
                f'MoveIt error code: {result.error_code.val}'
            )


# ======================================================
# MANUAL INPUT THREAD
# ======================================================

def manual_input_thread(command_queue, input_ready):
    """
    Read manual letters only when the drawing system is ready.

    input_ready controls when the next question appears.
    This prevents the input question from appearing
    immediately while the robot is drawing.
    """

    while True:

        # Wait until the main loop allows another input
        input_ready.wait()

        # Disable input until the current command is processed
        input_ready.clear()

        try:
            letter = input(
                "\nChoose a letter (M, J, O, A, K), "
                "or q to quit: "
            ).strip().upper()

        except EOFError:
            command_queue.put(('quit', None))
            return

        if letter in ('Q', 'QUIT', 'EXIT'):
            command_queue.put(('quit', None))
            return

        # Send the selected letter to the main ROS loop
        command_queue.put(('manual', letter))



def move_to_paper(self, duration_sec=1.5):
        """
        Move the TCP vertically to self.paper_z_m at the current X, Y
        (keeping the same orientation) before drawing starts.
        """
        self.get_logger().info(
            f'Moving TCP to paper Z: {self.paper_z_m:.4f} m '
            f'({self.paper_z_m * 1000.0:.1f} mm)...'
        )

        if not self.ik_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('IK service /compute_ik is not available!')
            return False

        if not self.execute_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('ExecuteTrajectory action server not available!')
            return False

        # Wait for current TF (base_link -> tcp_link)
        start_wait = time.monotonic()
        while not self.tf_buffer.can_transform('base_link', 'tcp_link', rclpy.time.Time()):
            if time.monotonic() - start_wait > 10.0:
                self.get_logger().error('TCP transform not available!')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        transform = self.tf_buffer.lookup_transform('base_link', 'tcp_link', rclpy.time.Time())

        # Wait for current joint states
        start_wait = time.monotonic()
        while self.current_joint_state is None:
            if time.monotonic() - start_wait > 10.0:
                self.get_logger().error('Could not receive joint states.')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        # Target pose: keep current X, Y, and orientation; set Z = self.paper_z_m
        target_pose = Pose()
        target_pose.position.x = START_X_M
        target_pose.position.y = START_Y_M
        target_pose.position.z = self.paper_z_m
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
        current_pos = dict(zip(self.current_joint_state.name, self.current_joint_state.position))
        target_pos = dict(zip(solution.joint_state.name, solution.joint_state.position))

        if not all(n in current_pos and n in target_pos for n in joint_names):
            self.get_logger().error('Missing arm joints for move_to_paper_z.')
            return False

        # Build a 2-point trajectory (current -> paper_z)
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

        # Execute directly (without start_tcp_tracking so RViz doesn't record this move)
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
# MAIN FUNCTION
# ======================================================

def main(args=None):

    # Initialize ROS 2
    rclpy.init(args=args)

    # Create the drawing node
    node = TrajectoryDrawer()

    # --------------------------------------------------
    # START MANUAL INPUT THREAD
    # --------------------------------------------------

    # Keyboard input runs in a separate thread.
    # This allows the main thread to continue processing ROS callbacks.
    # Controls when the next manual input question appears
    input_ready = threading.Event()

    # Allow the first question to appear immediately
    input_ready.set()

    input_thread = threading.Thread(
        target=manual_input_thread,
        args=(node.command_queue, input_ready),
        daemon=True
    )

    input_thread.start()

    try:

        # Main ROS loop
        while rclpy.ok():

            # Process subscriptions and timers
            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

            if node.state != 'DRAWING':
                continue
            # Check whether a manual or CV command is available
            try:

                source, letter = node.command_queue.get_nowait()

            except queue.Empty:

                # No command is available yet
                continue

            # Stop the program if the user requested exit
            if source == 'quit':
                break

            # Ignore both CV and manual commands unless coordinator says DRAWING
            if node.state != 'DRAWING':
                node.get_logger().warn(
                    f'Ignoring {source} letter "{letter}" because state is {node.state}'
                )
                input_ready.set()
                continue
            
            # Validate the received letter
            if letter not in SUPPORTED_LETTERS:

                print(
                    f"Invalid letter: {letter}. "
                    "Supported letters: M, J, O, A, K"
                )

                # Allow another input after invalid input
                input_ready.set()

                continue

            node.get_logger().info(
                f'Starting letter {letter} from {source}'
            )

            # --------------------------------------------------
            # MOVE TO INITIAL POSITION ONLY IF MANUAL COMMAND
            # --------------------------------------------------
            
            if node.move_arm():
                if node.move_to_paper():
                    node.plan_letter(letter)
                    
            # Drawing command is finished, whether successful or not.
            # Allow the manual input thread to ask for another letter.
            print("\nDrawing finished. Ready for the next letter.")
            node.drawing_complete_pub.publish(Bool(data=True))
            input_ready.set()
    except KeyboardInterrupt:

        print("\nDrawing interrupted.")

    finally:

        # Destroy the ROS node
        node.destroy_node()

        # Shut down ROS 2
        if rclpy.ok():

            rclpy.shutdown()


# ======================================================
# PROGRAM ENTRY POINT
# ======================================================

if __name__ == "__main__":

    main()
