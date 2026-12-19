import rclpy
 
from rclpy.node import Node
from rclpy.action import ActionClient
 
import time
 
from sensor_msgs.msg import JointState
 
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

# Joint limits from the URDF (rad). Commands are kept slightly inside them
# so the robot is never left exactly on a limit (MoveIt rejects that state).
JOINT_LIMITS = {
    'rotating_base_joint': (-3.14, 3.14),
    'shoulder_joint': (-1.5708, 1.5708),
    'forearm_joint': (-1.5708, 1.5708),
    'gripper_joint': (-1.5708, 1.5708)
}
JOINT_LIMIT_MARGIN = 0.001


def keep_inside_limits(joint_name, value):

    lower, upper = JOINT_LIMITS[joint_name]

    return min(
        max(value, lower + JOINT_LIMIT_MARGIN),
        upper - JOINT_LIMIT_MARGIN
    )
 
 
class TrajectoryDrawer(Node):
 
    def __init__(self):
 
        super().__init__('trajectory_drawer')
 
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
        self.path_tracking_active = False
        self.path_points = []
 
        # Sample TCP position at approximately 30 Hz
        self.path_timer = self.create_timer(
            0.033,
            self.track_tcp_path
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
 
        marker.type = Marker.LINE_STRIP
 
        marker.action = Marker.ADD
 
        marker.pose.orientation.w = 1.0
 
        marker.scale.x = 0.0015
 
        marker.color.r = 0.0
 
        marker.color.g = 0.7
 
        marker.color.b = 1.0
 
        marker.color.a = 1.0
 
        marker.points = list(self.path_points)
 
        self.path_publisher.publish(marker)
 
 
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
 
            self.path_points.append(point)
 
            self.publish_tcp_path()
 
        except Exception as error:
 
            self.get_logger().warning(
                f'Could not track TCP: {error}'
            )
 
 
    def start_tcp_tracking(self):
 
        self.path_points = []
 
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
 
        self.get_logger().info(
            f'TCP path tracking stopped. '
            f'Recorded points: {len(self.path_points)}'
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
 
        # Joint order used by arm_controller
        joint_names = [
            'rotating_base_joint',
            'shoulder_joint',
            'forearm_joint',
            'gripper_joint'
        ]
 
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
 
        current_xy = (0.0, 0.0)
 
        elapsed_time = 0.0
 
        # [MODIFICATION 1] Remember the last joint values that IK solved
        last_good_positions = None
 
        # Generate ordered drawing actions
        actions = build_execution_sequence(strokes)
 
        # ----------------------------------------------
        # PROCESS DRAWING ACTIONS
        # ----------------------------------------------
 
        for action_index, action in enumerate(actions):
 
            action_type = action['action']
 
            target_points = []
 
            # MOVE TO START
            if action_type == 'MOVE_TO_START':
 
                current_xy = action['point']
 
                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    start_z + pen_lift
                ))
 
            # PEN DOWN
            elif action_type == 'PEN_DOWN':
 
                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    start_z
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
                            start_z
                        ))
 
                    current_xy = point
 
            # PEN UP
            elif action_type == 'PEN_UP':
 
                target_points.append((
                    current_xy[0],
                    current_xy[1],
                    start_z + pen_lift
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
 
                    # [MODIFICATION 3] Print the joint values of the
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
 
                # [MODIFICATION 2] Save this point as the last good one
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
# MAIN
# ------------------------------------------------------
 
def main(args=None):
 
    rclpy.init(args=args)
 
    node = TrajectoryDrawer()
 
    try:
        letter = input("Enter a letter to draw (M, J, O, A, K): ")
        letter = letter.strip().upper()
 
        if letter not in ['M', 'J', 'O', 'A', 'K']:
            print("Invalid letter! Supported letters: M, J, O, A, K")
            return
 
        if node.move_arm():
            node.plan_letter(letter)
        else:
            node.get_logger().error(
                'Drawing cancelled because initial movement failed.'
            )
 
    except KeyboardInterrupt:
        print("\nDrawing interrupted.")
 
    finally:
        node.destroy_node()
        rclpy.shutdown()
 