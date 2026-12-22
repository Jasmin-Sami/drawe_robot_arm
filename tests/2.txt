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
from geometry_msgs.msg import Pose, Point

# MoveIt actions
from moveit_msgs.action import MoveGroup, ExecuteTrajectory

# MoveIt messages
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    RobotTrajectory
)

# MoveIt service for inverse kinematics
from moveit_msgs.srv import GetCartesianPath

# TF2: gets the actual TCP position from the robot transforms
from tf2_ros import Buffer, TransformListener

# RViz marker message
from visualization_msgs.msg import Marker

# Functions that generate the letter shapes and drawing actions
from arm_drawing.letter_paths import (
    get_letter_strokes,
    build_execution_sequence
)


# ======================================================
# CONFIGURATION
# ======================================================

# Letter dimensions in millimeters
LETTER_WIDTH_MM = 60.0
LETTER_HEIGHT_MM = 80.0

# TCP height when the pen touches the paper.
# This value is measured relative to base_link, in meters.
# It is a default value until a new value arrives from Computer Vision.
PAPER_Z_M = 0.05

# Letters supported by the drawing system
SUPPORTED_LETTERS = ['M', 'J', 'O', 'A', 'K']

# Vertical movement step when approaching the paper
APPROACH_STEP_M = 0.005

# Maximum difference between TCP height and paper height
# that is accepted as pen-down.
PEN_DOWN_Z_TOLERANCE_M = 0.002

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
        self.cartesian_client = self.create_client(
            GetCartesianPath,
            '/compute_cartesian_path'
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
        if self.state != 'DRAWING':
            return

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
        if not (0.0 < new_z < float('inf')):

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
        lowest_z_mm = 0.0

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
    # BUILD CARTESIAN DRAWING TRAJECTORY
    # ======================================================

    def build_cartesian_trajectory(self, strokes, start_pose):
        """
        Convert the requested letter strokes into a joint trajectory.

        The function:
        1. Reads the current robot state.
        2. Generates approach, move, pen-down, draw and pen-up actions as Pose waypoints.
        3. Calls /compute_cartesian_path once to build the joint trajectory.

        Args:
            strokes: Letter strokes generated by letter_paths.py.
            start_pose: Current TCP pose.

        Returns:
            JointTrajectory, or None if trajectory generation fails.
        """

        self.get_logger().info(
            'Building drawing trajectory using /compute_cartesian_path...'
        )

        # Make sure the Cartesian path service is available
        if not self.cartesian_client.wait_for_service(timeout_sec=10.0):

            self.get_logger().error(
                'Cartesian service /compute_cartesian_path is not available!'
            )

            return None

        # Current TCP position
        start_x = start_pose.position.x
        start_y = start_pose.position.y
        start_z = start_pose.position.z

        # Keep the same TCP orientation throughout drawing
        orientation = start_pose.orientation

        # Height used to lift the pen between separate strokes
        pen_lift = 0.005

        # TCP heights when drawing and when the pen is lifted
        draw_z = self.paper_z_m
        lift_z = self.paper_z_m + pen_lift

        # Reset planned target positions for the new letter
        self.planned_targets = []

        self.get_logger().info(
            f'Paper height (TCP z): {draw_z * 1000.0:.1f} mm'
        )
        
        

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
                
        # Cartesian pose waypoints building
        waypoints = []

        # Save the latest actual robot state
        current_joint_state = self.current_joint_state

        # Letter coordinates start at the origin
        current_xy = (0.0, 0.0)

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

            # ----------------------------------------------
            # APPROACH
            # ----------------------------------------------

            if action_type == 'APPROACH':

                # Move vertically above the paper
                for approach_z in action['heights']:

                    p = Pose()
                    p.position.x = start_x
                    p.position.y = start_y
                    p.position.z = approach_z
                    p.orientation = orientation
                    waypoints.append(p)

            # ----------------------------------------------
            # MOVE TO START OF A STROKE
            # ----------------------------------------------

            elif action_type == 'MOVE_TO_START':

                current_xy = action['point']

                p = Pose()
                p.position.x = start_x - current_xy[1] / 1000.0
                p.position.y = start_y + current_xy[0] / 1000.0
                p.position.z = lift_z
                p.orientation = orientation
                waypoints.append(p)

            # ----------------------------------------------
            # LOWER THE PEN
            # ----------------------------------------------

            elif action_type == 'PEN_DOWN':
                p = Pose()
                p.position.x = start_x - current_xy[1] / 1000.0
                p.position.y = start_y + current_xy[0] / 1000.0
                p.position.z = draw_z
                p.orientation = orientation
                waypoints.append(p)

            # ----------------------------------------------
            # DRAW THE STROKE
            # ----------------------------------------------

            elif action_type == 'DRAW':

                for x_mm, y_mm in action['points']:
                    p = Pose()
                    p.position.x = start_x - y_mm / 1000.0
                    p.position.y = start_y + x_mm / 1000.0
                    p.position.z = draw_z
                    p.orientation = orientation
                    waypoints.append(p)
                    self.planned_targets.append((p.position.x, p.position.y, p.position.z))
                    current_xy = (x_mm, y_mm)

            # ----------------------------------------------
            # LIFT THE PEN
            # ----------------------------------------------

            elif action_type == 'PEN_UP':

                p = Pose()
                p.position.x = start_x - current_xy[1] / 1000.0
                p.position.y = start_y + current_xy[0] / 1000.0
                p.position.z = lift_z
                p.orientation = orientation
                waypoints.append(p)

            # Log the action currently being processed
            self.get_logger().info(
                f'Processing action {action_index + 1}/'
                f'{len(actions)}: {action_type}'
            )

        # --------------------------------------------------
        # CALL /compute_cartesian_path
        # --------------------------------------------------

        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.header.stamp = self.get_clock().now().to_msg()
        req.start_state.joint_state = current_joint_state
        req.group_name = 'arm'
        req.link_name = 'tcp_link'
        req.waypoints = waypoints
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = False

        self.get_logger().info(
            f'Requesting Cartesian path for {len(waypoints)} waypoints...'
        )

        future = self.cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()

        if res is None or res.error_code.val != 1:
            code = res.error_code.val if res else 'None'
            self.get_logger().error(
                f'Cartesian path failed (error_code={code})'
            )
            return None

        trajectory = res.solution.joint_trajectory

        # --------------------------------------------------
        # CHECK THE GENERATED TRAJECTORY
        # --------------------------------------------------

        if not trajectory.points:

            self.get_logger().error(
                'No trajectory points were generated.'
            )

            return None

        self.get_logger().info(
            f'Cartesian path solved: {res.fraction * 100.0:.1f}% of path '
            f'({len(trajectory.points)} points).'
        )

        if res.fraction < 0.95:

            self.get_logger().error(
                f'Incomplete Cartesian path ({res.fraction * 100.0:.1f}%). '
                'Cancelling draw.'
            )

            return None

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
            'gripper_joint': 1.57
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

        # Calculate all cartesian trajectory points before starting execution.
        # If cartesian trajectory generation fails, the incomplete trajectory is not executed.
        trajectory = self.build_cartesian_trajectory(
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
            
            if source=='vision' or node.move_arm():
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
