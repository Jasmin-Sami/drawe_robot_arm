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
from moveit_msgs.srv import GetPositionIK, GetPositionFK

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
LETTER_WIDTH_MM = 30.0
LETTER_HEIGHT_MM = 40.0

# TCP height when the pen touches the paper.
# This value is measured relative to base_link, in meters.
# It is a default value until a new value arrives from Computer Vision.
PAPER_Z_M = 0.0

# Letters supported by the drawing system
SUPPORTED_LETTERS = ['M', 'J', 'O', 'A', 'K']

# Vertical movement step when approaching the paper
APPROACH_STEP_M = 0.005

# Maximum difference between TCP height and paper height
# that is accepted as pen-down.
PEN_DOWN_Z_TOLERANCE_M = 0.002

# --------------------------------------------------
# PEN TIP
# --------------------------------------------------

# Vector from the origin of tcp_link to the PEN TIP, written in the
# tcp_link axes (x, y, z) in meters. No new link is needed: the offset
# is applied only inside this code, so the IK moves the pen tip, not
# the TCP. (0, 0, 0) = old behaviour (the TCP itself draws).
# Measure it with calibrate_pen_tip.py every time the pen is moved.
#
# With the offset set, PAPER_Z_M and /hand_controller/paper_z mean:
# "height of the paper surface (pen tip touching) in base_link".
PEN_TIP_OFFSET_M = (0.0657, 0.0405, 0.0002)

# True  = /hand_controller/paper_z is the height of tcp_link when the
#         pen tip touches the paper (the code converts it to tip height).
# False = it is already the height of the pen tip.
PAPER_Z_IS_TCP_Z = True

# The IK is repeated until the pen tip is this close to its target
TIP_IK_MAX_ITERATIONS = 10
TIP_IK_TOLERANCE_M = 0.0003

# --------------------------------------------------
# LETTER PLACEMENT
# --------------------------------------------------

# True  = the letter "up" direction is the direction pointing away
#         from the robot base through the starting pen position, so the
#         letter is square in front of the arm (no sideways tilt).
# False = old behaviour: "up" is always -X of base_link.
ALIGN_LETTER_TO_ARM = True

# Fine trim of the letter rotation in degrees. Use it only if the
# drawn letter is still tilted after ALIGN_LETTER_TO_ARM.
# Positive = the letter is rotated counter-clockwise seen from above.
LETTER_ROTATION_DEG = 0.0

# --------------------------------------------------
# EMPIRICAL COMPENSATION (tune small and work upward)
# --------------------------------------------------
# These three numbers hide the difference between the model and the
# real arm. They were needed when the TCP was drawing instead of the
# pen tip. With PEN_TIP_OFFSET_M calibrated, start from 0.0 and only
# raise them if the measured letter is still too small / too low.
# (Old TCP-based values were 0.10, 0.05 and -0.25.)

# Extra outward reach, as a fraction of the distance already moved
# away from the base (0.10 = the outward part of the letter is
# stretched by 10 %).
RADIAL_SCALE = 0.0

# Extra sideways movement as a fraction of the letter width
# (0.05 = the letter is 5 % wider). Compensates a base servo that
# turns a little less than commanded.
BASE_Y_LAG_BOOST = 0.0

# Pen height change per meter of outward reach (-0.25 = 2.5 mm lower
# for every 10 mm further from the base). Compensates a pen that rises
# when the arm stretches.
Z_TILT_SLOPE = 0.0

# --------------------------------------------------
# SPEED AND SMOOTHNESS
# --------------------------------------------------

# Pen-tip PEAK speeds in mm/s. Every straight segment starts and stops
# smoothly, so the average speed is about 2/3 of these values.
DRAW_SPEED_MM_S = 15.0
TRAVEL_SPEED_MM_S = 40.0
VERTICAL_SPEED_MM_S = 15.0

# Shortest time allowed for one segment and between two points
MIN_ACTION_TIME_S = 0.3
MIN_POINT_GAP_S = 0.01

# The finished trajectory is resampled at this fixed time step, so the
# servos receive many small steps instead of a few big ones.
RESAMPLE_DT_S = 0.05

# Paper drawn in RViz (a white sheet around the letter) and pen preview
PAPER_MARGIN_MM = 20.0
PAPER_THICKNESS_M = 0.001
PEN_PREVIEW_EXTRA_M = 0.03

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

# Range the REAL servos can reach (radians). serial_bridge clamps the
# servo angle to 0-180 degrees, so anything outside this range is
# silently cut on the real arm and the letter gets distorted.
SERVO_LIMITS = {
    'rotating_base_joint': (-1.5708, 1.5708),
    'shoulder_joint': (-0.8727, 1.5708),
    'forearm_joint': (-1.5708, 1.0472),
    'gripper_joint': (-1.3970, 1.5708)
}

# False = only warn when a joint is outside SERVO_LIMITS.
# True  = cancel the drawing instead.
ENFORCE_SERVO_LIMITS = False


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
# PEN TIP AND TIMING HELPERS
# ======================================================

def rotate_vector(q, v):
    """Rotate vector v (x, y, z) by quaternion q (x, y, z, w)."""
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx)
    )


def tip_from_tcp(position, orientation):
    """Pen tip position (x, y, z) from the TCP pose."""
    ox, oy, oz = rotate_vector(orientation, PEN_TIP_OFFSET_M)
    return (position.x + ox, position.y + oy, position.z + oz)


def inverse_smoothstep(s):
    """Inverse of s(u) = 3u^2 - 2u^3 for s in [0, 1]."""
    s = min(max(s, 0.0), 1.0)
    return 0.5 - math.sin(math.asin(1.0 - 2.0 * s) / 3.0)


def segment_timing(positions, previous, speed_mm_s):
    """
    Times of the points of ONE straight segment.

    The tip starts and stops smoothly (s(u) = 3u^2 - 2u^3), and the
    duration comes from the length and the requested peak speed.

    Returns (times, duration) in seconds from the segment start.
    """

    distances = []
    total = 0.0
    last = previous

    for position in positions:
        total += math.dist(last, position)
        distances.append(total)
        last = position

    duration = max(
        1.5 * total * 1000.0 / speed_mm_s,
        MIN_ACTION_TIME_S
    )

    times = []

    for i, distance in enumerate(distances):

        if total > 1e-9:
            fraction = distance / total
        else:
            fraction = (i + 1) / len(distances)

        point_time = duration * inverse_smoothstep(fraction)

        if times:
            point_time = max(point_time, times[-1] + MIN_POINT_GAP_S)

        times.append(point_time)

    if times:
        duration = max(duration, times[-1])
        times[-1] = duration

    return times, duration


def action_timing(positions, previous, speed_mm_s, segment_ends):
    """
    Times of all points of one action.

    segment_ends lists the index after the last point of every
    straight segment (the corner of a letter). The pen stops
    smoothly at every corner, which gives clean corners and gentle
    servo movement.

    Returns (times, duration).
    """

    times = []
    offset = 0.0
    start = 0
    last = previous

    for end in segment_ends:

        if end <= start:
            continue

        segment = positions[start:end]

        segment_times, duration = segment_timing(
            segment,
            last,
            speed_mm_s
        )

        times.extend(offset + t for t in segment_times)

        offset += duration
        last = segment[-1]
        start = end

    return times, offset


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

        # Forward kinematics: gives the real TCP orientation of an IK
        # solution (needed to locate the pen tip).
        self.fk_client = self.create_client(
            GetPositionFK,
            '/compute_fk'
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

        # Paper rectangle drawn in RViz: (center x, center y,
        # size along letter-right, size along letter-up, yaw).
        # It is set when a letter is planned.
        self.paper_rect = None

        # Joints already reported as outside the servo range
        self.servo_warned = set()

        # Draws the paper and the pen (TCP -> pen tip) in RViz on the
        # same /tcp_path topic, so no new RViz display is needed.
        self.preview_timer = self.create_timer(
            0.1,
            self.publish_preview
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

        # CV reports the TCP height at the moment the pen tip touches
        # the paper. Convert it to the height of the pen tip.
        if PAPER_Z_IS_TCP_Z:

            try:

                transform = self.tf_buffer.lookup_transform(
                    'base_link',
                    'tcp_link',
                    rclpy.time.Time()
                )

                new_z += rotate_vector(
                    transform.transform.rotation,
                    PEN_TIP_OFFSET_M
                )[2]

            except Exception as error:

                self.get_logger().warning(
                    f'Paper Z ignored, no TCP transform: {error}'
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

            # Create a point containing the actual PEN TIP position
            # (TCP position + pen offset rotated by TCP orientation)
            tip_x, tip_y, tip_z = tip_from_tcp(
                transform.transform.translation,
                transform.transform.rotation
            )

            point = Point()

            point.x = tip_x
            point.y = tip_y
            point.z = tip_z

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
    # PAPER AND PEN PREVIEW
    # ======================================================

    def publish_preview(self):
        """
        Show a white paper and the pen in RViz.

        The pen is a line along the pen axis: from above the TCP down
        to the pen tip, so the calibration can be checked visually.
        """

        now = self.get_clock().now().to_msg()

        # ---- Paper
        if self.paper_rect is not None:

            center_x, center_y, size_right, size_up, yaw = (
                self.paper_rect
            )

            paper = Marker()

            paper.header.frame_id = 'base_link'
            paper.header.stamp = now
            paper.ns = 'paper'
            paper.id = 0
            paper.type = Marker.CUBE
            paper.action = Marker.ADD

            paper.pose.position.x = center_x
            paper.pose.position.y = center_y
            paper.pose.position.z = (
                self.paper_z_m - PAPER_THICKNESS_M / 2.0
            )

            paper.pose.orientation.z = math.sin(yaw / 2.0)
            paper.pose.orientation.w = math.cos(yaw / 2.0)

            paper.scale.x = size_right
            paper.scale.y = size_up
            paper.scale.z = PAPER_THICKNESS_M

            paper.color.r = 0.95
            paper.color.g = 0.95
            paper.color.b = 0.95
            paper.color.a = 1.0

            self.path_publisher.publish(paper)

        # ---- Pen
        try:

            transform = self.tf_buffer.lookup_transform(
                'base_link',
                'tcp_link',
                rclpy.time.Time()
            )

        except Exception:

            return

        tcp = transform.transform.translation

        tip_x, tip_y, tip_z = tip_from_tcp(
            tcp,
            transform.transform.rotation
        )

        pen_length = math.dist(
            (tip_x, tip_y, tip_z),
            (tcp.x, tcp.y, tcp.z)
        )

        if pen_length < 1e-6:
            return

        # Unit vector from the tip toward the TCP (along the pen)
        ux = (tcp.x - tip_x) / pen_length
        uy = (tcp.y - tip_y) / pen_length
        uz = (tcp.z - tip_z) / pen_length

        top = Point()

        top.x = tcp.x + ux * PEN_PREVIEW_EXTRA_M
        top.y = tcp.y + uy * PEN_PREVIEW_EXTRA_M
        top.z = tcp.z + uz * PEN_PREVIEW_EXTRA_M

        tip = Point()

        tip.x = tip_x
        tip.y = tip_y
        tip.z = tip_z

        pen = Marker()

        pen.header.frame_id = 'base_link'
        pen.header.stamp = now
        pen.ns = 'pen'
        pen.id = 0
        pen.type = Marker.LINE_LIST
        pen.action = Marker.ADD

        pen.pose.orientation.w = 1.0
        pen.scale.x = 0.008

        pen.color.r = 1.0
        pen.color.g = 0.55
        pen.color.b = 0.06
        pen.color.a = 1.0

        pen.points = [top, tip]

        self.path_publisher.publish(pen)

        nib = Marker()

        nib.header.frame_id = 'base_link'
        nib.header.stamp = now
        nib.ns = 'pen_tip'
        nib.id = 0
        nib.type = Marker.SPHERE
        nib.action = Marker.ADD

        nib.pose.position = tip
        nib.pose.orientation.w = 1.0

        nib.scale.x = 0.008
        nib.scale.y = 0.008
        nib.scale.z = 0.008

        nib.color.r = 0.1
        nib.color.g = 0.2
        nib.color.b = 0.8
        nib.color.a = 1.0

        self.path_publisher.publish(nib)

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

    def calculate_tcp_pose(self, robot_state):
        """
        Forward kinematics: TCP pose (base_link) of a robot state.
        Returns a Pose, or None on failure.
        """

        request = GetPositionFK.Request()

        request.header.frame_id = 'base_link'
        request.fk_link_names = ['tcp_link']
        request.robot_state = robot_state

        future = self.fk_client.call_async(request)

        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if (
            response is None
            or response.error_code.val != 1
            or not response.pose_stamped
        ):

            self.get_logger().error('FK service call failed.')

            return None

        return response.pose_stamped[0].pose

    def calculate_tip_ik(self, tip_position, rotation, seed_state):
        """
        IK for the PEN TIP position.

        MoveIt solves for tcp_link, so the TCP target is
        tip_target - R * offset. The IK ignores orientation, so R
        changes slightly with each solution; the IK is repeated until
        the tip error is smaller than TIP_IK_TOLERANCE_M.

        Returns (solution, rotation) or (None, rotation).
        """

        offset_is_zero = all(v == 0.0 for v in PEN_TIP_OFFSET_M)

        solution = None
        error = 0.0

        for _ in range(TIP_IK_MAX_ITERATIONS):

            ox, oy, oz = rotate_vector(rotation, PEN_TIP_OFFSET_M)

            tcp_target = Pose()

            tcp_target.position.x = tip_position.x - ox
            tcp_target.position.y = tip_position.y - oy
            tcp_target.position.z = tip_position.z - oz
            tcp_target.orientation = rotation

            solution = self.calculate_ik(tcp_target, seed_state)

            if solution is None or offset_is_zero:

                return solution, rotation

            tcp_pose = self.calculate_tcp_pose(solution)

            if tcp_pose is None:

                return None, rotation

            rotation = tcp_pose.orientation

            tip_x, tip_y, tip_z = tip_from_tcp(
                tcp_pose.position,
                tcp_pose.orientation
            )

            error = math.sqrt(
                (tip_x - tip_position.x) ** 2
                + (tip_y - tip_position.y) ** 2
                + (tip_z - tip_position.z) ** 2
            )

            if error <= TIP_IK_TOLERANCE_M:

                return solution, rotation

        self.get_logger().warning(
            f'Pen-tip IK did not converge '
            f'(error {error * 1000.0:.2f} mm)'
        )

        return solution, rotation

    def letter_point_to_base(self, x_mm, y_mm, z, frame):
        """
        Convert a letter point (millimeters) to a pen-tip target in
        base_link, including the empirical compensation.

        frame = (start_x, start_y, up_x, up_y, right_x, right_y,
                 start_r)
        """

        start_x, start_y, up_x, up_y, right_x, right_y, start_r = frame

        right_m = x_mm / 1000.0
        up_m = y_mm / 1000.0

        # Position without compensation
        raw_x = start_x + up_x * up_m + right_x * right_m
        raw_y = start_y + up_y * up_m + right_y * right_m

        # Extra distance from the base compared with the start point
        raw_r = math.hypot(raw_x, raw_y)
        delta_r = max(0.0, raw_r - start_r)

        # Unit vector pointing away from the base axis at the start
        out_x = start_x / start_r
        out_y = start_y / start_r

        # Outward stretch + sideways stretch
        target_x = (
            raw_x
            + out_x * delta_r * RADIAL_SCALE
            + right_x * right_m * BASE_Y_LAG_BOOST
        )

        target_y = (
            raw_y
            + out_y * delta_r * RADIAL_SCALE
            + right_y * right_m * BASE_Y_LAG_BOOST
        )

        # Height change with outward reach
        target_r = math.hypot(target_x, target_y)

        target_z = z + (target_r - start_r) * Z_TILT_SLOPE

        return target_x, target_y, target_z

    def resample_trajectory(self, trajectory, dt):
        """
        Resample the joint trajectory at a fixed time step by linear
        interpolation. The servos then get a steady stream of small
        steps instead of a few big ones.
        """

        points = trajectory.points

        times = [
            p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            for p in points
        ]

        end_time = times[-1]

        resampled = JointTrajectory()

        resampled.joint_names = trajectory.joint_names

        def add_point(t, positions):

            point = JointTrajectoryPoint()

            point.positions = positions

            point.time_from_start = Duration(
                sec=int(t),
                nanosec=int((t % 1.0) * 1_000_000_000)
            )

            resampled.points.append(point)

        index = 0
        step = 0

        while True:

            t = step * dt

            if t >= end_time:
                break

            while index < len(points) - 2 and times[index + 1] < t:
                index += 1

            t0 = times[index]
            t1 = times[index + 1]

            alpha = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
            alpha = min(max(alpha, 0.0), 1.0)

            add_point(t, [
                a + (b - a) * alpha
                for a, b in zip(
                    points[index].positions,
                    points[index + 1].positions
                )
            ])

            step += 1

        # The last point is always the real last point
        add_point(end_time, list(points[-1].positions))

        return resampled

    def report_joint_smoothness(self, joint_log, joint_names):
        """
        Print how smooth the commanded joint angles are while drawing.

        Large steps or many direction reversals here mean the IK
        solution itself is noisy. Smooth numbers here with a shaky
        real drawing point to the servos, the power supply or the
        mechanics.
        """

        max_step = [0.0] * len(joint_names)
        reversals = [0] * len(joint_names)
        last_sign = [0] * len(joint_names)

        for previous, current in zip(joint_log[:-1], joint_log[1:]):

            if (
                previous[0] != current[0]
                or current[1] != 'DRAW'
            ):

                last_sign = [0] * len(joint_names)

                continue

            for j in range(len(joint_names)):

                step = math.degrees(current[2][j] - previous[2][j])

                max_step[j] = max(max_step[j], abs(step))

                if abs(step) < 0.02:
                    continue

                sign = 1 if step > 0 else -1

                if last_sign[j] != 0 and sign != last_sign[j]:
                    reversals[j] += 1

                last_sign[j] = sign

        self.get_logger().info(
            'Joint smoothness while drawing -> '
            + ', '.join(
                f'{name}: max step {step:.2f} deg, '
                f'reversals {count}'
                for name, step, count in zip(
                    joint_names,
                    max_step,
                    reversals
                )
            )
        )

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

        if any(v != 0.0 for v in PEN_TIP_OFFSET_M):

            if not self.fk_client.wait_for_service(timeout_sec=10.0):

                self.get_logger().error(
                    'FK service /compute_fk is not available!'
                )

                return None

        # Current PEN TIP position (not the TCP)
        start_x, start_y, start_z = tip_from_tcp(
            start_pose.position,
            start_pose.orientation
        )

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
            f'Paper height (pen tip z): {draw_z * 1000.0:.1f} mm'
        )

        # --------------------------------------------------
        # LETTER FRAME
        # --------------------------------------------------

        start_r = math.hypot(start_x, start_y)

        if ALIGN_LETTER_TO_ARM and start_r > 1e-6:

            # "Up" points away from the base axis through the start
            up_x = start_x / start_r
            up_y = start_y / start_r

        else:

            up_x, up_y = -1.0, 0.0

            if start_r <= 1e-6:
                start_r = 1e-6

        # Optional manual trim of the letter rotation
        trim = math.radians(LETTER_ROTATION_DEG)

        up_x, up_y = (
            up_x * math.cos(trim) - up_y * math.sin(trim),
            up_x * math.sin(trim) + up_y * math.cos(trim)
        )

        # "Right" is "up" turned 90 degrees clockwise (seen from above)
        right_x, right_y = up_y, -up_x

        letter_frame = (
            start_x, start_y,
            up_x, up_y,
            right_x, right_y,
            start_r
        )

        self.get_logger().info(
            f'Letter up direction: '
            f'{math.degrees(math.atan2(up_y, up_x)):.1f} deg '
            f'(base_link, from +X)'
        )

        # Paper shown in RViz: letter area plus a margin
        margin = PAPER_MARGIN_MM / 1000.0
        letter_w = LETTER_WIDTH_MM / 1000.0
        letter_h = LETTER_HEIGHT_MM / 1000.0

        self.paper_rect = (
            start_x + up_x * letter_h / 2.0 + right_x * letter_w / 2.0,
            start_y + up_y * letter_h / 2.0 + right_y * letter_w / 2.0,
            letter_w + 2.0 * margin,
            letter_h + 2.0 * margin,
            math.atan2(right_y, right_x)
        )

        # Speed used for each type of action
        action_speeds = {
            'APPROACH': VERTICAL_SPEED_MM_S,
            'MOVE_TO_START': TRAVEL_SPEED_MM_S,
            'PEN_DOWN': VERTICAL_SPEED_MM_S,
            'DRAW': DRAW_SPEED_MM_S,
            'PEN_UP': VERTICAL_SPEED_MM_S
        }

        # Joints already reported as outside the servo range
        self.servo_warned = set()

        # Every commanded joint solution, for the smoothness report
        joint_log = []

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

        # Tip position where the previous action ended
        previous_position = (start_x, start_y, start_z)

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

            # Index after the last point of every straight segment
            segment_ends = []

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

                    # The pen stops smoothly at every corner
                    segment_ends.append(len(target_points))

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
            # TIMING OF THIS ACTION
            # --------------------------------------------------

            if not segment_ends:
                segment_ends = [len(target_points)]

            # Compensated pen-tip target of every point
            action_positions = [
                self.letter_point_to_base(
                    point_x,
                    point_y,
                    point_z,
                    letter_frame
                )
                for point_x, point_y, point_z in target_points
            ]

            action_times, action_duration = action_timing(
                action_positions,
                previous_position,
                action_speeds[action_type],
                segment_ends
            )

            action_start_time = elapsed_time

            # --------------------------------------------------
            # CALCULATE IK FOR EVERY TARGET POINT
            # --------------------------------------------------

            for point_index, (x_mm, y_mm, target_z) in enumerate(
                target_points
            ):

                target_pose = Pose()

                # Pen-tip target in the robot base frame
                (
                    target_pose.position.x,
                    target_pose.position.y,
                    target_pose.position.z
                ) = action_positions[point_index]

                # Calculate the joint positions for this pen-tip
                # position. The orientation is free (position-only IK)
                # and is updated from every solution.
                solution, orientation = self.calculate_tip_ik(
                    target_pose.position,
                    orientation,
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

                # Check that the real servos can reach this solution
                for name in joint_names:

                    low, high = SERVO_LIMITS[name]
                    value = positions_by_name[name]

                    if low - 0.01 <= value <= high + 0.01:
                        continue

                    message = (
                        f'{name} = {value:.3f} rad is outside the '
                        f'servo range [{low:.3f}, {high:.3f}] '
                        f'(action {action_type}, '
                        f'x={x_mm:.1f} y={y_mm:.1f} mm)'
                    )

                    if ENFORCE_SERVO_LIMITS:

                        self.get_logger().error(
                            message + '. Drawing cancelled.'
                        )

                        return None

                    if name not in self.servo_warned:

                        self.servo_warned.add(name)

                        self.get_logger().warning(message)

                # Create a new trajectory point
                trajectory_point = JointTrajectoryPoint()

                # Apply joint limits before storing the solution
                trajectory_point.positions = [
                    keep_inside_limits(name, positions_by_name[name])
                    for name in joint_names
                ]

                # Assign time to this trajectory point
                point_time = (
                    action_start_time + action_times[point_index]
                )

                trajectory_point.time_from_start = Duration(
                    sec=int(point_time),
                    nanosec=int(
                        (point_time % 1.0) * 1_000_000_000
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

                joint_log.append((
                    action_index,
                    action_type,
                    list(trajectory_point.positions)
                ))

            # The next action starts when this one ends
            elapsed_time = action_start_time + action_duration

            if action_positions:
                previous_position = action_positions[-1]

        # --------------------------------------------------
        # CHECK THE GENERATED TRAJECTORY
        # --------------------------------------------------

        if not trajectory.points:

            self.get_logger().error(
                'No trajectory points were generated.'
            )

            return None

        self.report_joint_smoothness(joint_log, joint_names)

        # Resample at a fixed time step for smooth servo movement
        trajectory = self.resample_trajectory(
            trajectory,
            RESAMPLE_DT_S
        )

        self.get_logger().info(
            f'IK trajectory generated successfully: '
            f'{len(trajectory.points)} points, '
            f'duration {elapsed_time:.1f} s.'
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