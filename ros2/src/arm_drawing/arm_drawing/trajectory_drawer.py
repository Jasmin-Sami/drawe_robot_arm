import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint

import time

from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetCartesianPath
from tf2_ros import Buffer, TransformListener, TransformException

class TrajectoryDrawer(Node):

    def __init__(self):
        super().__init__('trajectory_drawer')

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
    def move_arm(self):

        self.get_logger().info('Waiting for MoveIt...')

        if not self.move_group_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('MoveIt action server not available!')
            return

        goal = MoveGroup.Goal()

        # Planning group
        goal.request.group_name = 'arm'

        # Planning settings
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0

        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1

        # Current joint positions + small base movement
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

        # Plan and execute
        goal.planning_options.plan_only = False

        self.get_logger().info('Sending movement request to MoveIt...')

        future = self.move_group_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Movement request rejected!')
            return

        self.get_logger().info('Goal accepted. Waiting for execution...')

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code.val == 1:
            self.get_logger().info('Movement completed successfully!')
        else:
            self.get_logger().error(
                f'Movement failed. MoveIt error code: {result.error_code.val}'
            )

    def test_cartesian_plan(self):

        self.get_logger().info('Waiting for Cartesian Path service...')

        if not self.cartesian_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Cartesian Path service not available!')
            return

        # Wait until TF is available
        self.get_logger().info('Waiting for TCP transform...')

        start_time = time.monotonic()

        while not self.tf_buffer.can_transform(
            'base_link',
            'tcp_link',
            rclpy.time.Time()
        ):
            if time.monotonic() - start_time > 10.0:
                self.get_logger().error('TCP transform not available!')
                return

            rclpy.spin_once(self, timeout_sec=0.1)

        # Get current TCP pose relative to base_link
        transform = self.tf_buffer.lookup_transform(
            'base_link',
            'tcp_link',
            rclpy.time.Time()
        )

        # Create Cartesian waypoint
        waypoint = Pose()

        waypoint.position.x = transform.transform.translation.x + 0.002
        waypoint.position.y = transform.transform.translation.y
        waypoint.position.z = transform.transform.translation.z

        waypoint.orientation = transform.transform.rotation

        # Create service request
        request = GetCartesianPath.Request()

        request.start_state.is_diff = True
        request.header.frame_id = 'base_link'
        request.header.stamp = self.get_clock().now().to_msg()

        request.group_name = 'arm'
        request.link_name = 'tcp_link'

        request.waypoints.append(waypoint)

        request.max_step = 0.001
        request.jump_threshold = 0.0

        request.prismatic_jump_threshold = 0.0
        request.revolute_jump_threshold = 0.0

        request.avoid_collisions = True

        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1

        self.get_logger().info(
            'Requesting Cartesian path: 2 mm along X...'
        )

        # Call Cartesian Path service
        future = self.cartesian_client.call_async(request)

        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response is None:
            self.get_logger().error('Cartesian planning service failed!')
            return

        # Check planning result
        self.get_logger().info(
            f'Cartesian fraction: {response.fraction:.3f}'
        )

        self.get_logger().info(
            f'MoveIt error code: {response.error_code.val}'
        )

        if response.error_code.val == 1 and response.fraction >= 0.999:

            self.get_logger().info(
                'Cartesian path planned successfully!'
            )

            self.get_logger().info(
                f'Number of trajectory points: '
                f'{len(response.solution.joint_trajectory.points)}'
            )

            self.execute_cartesian_trajectory(
                response.solution
            )

        else:

            self.get_logger().error(
                'Cartesian path planning was incomplete or failed!'
            )

    def execute_cartesian_trajectory(self, trajectory):

        self.get_logger().info(
            'Waiting for ExecuteTrajectory action server...'
        )

        if not self.execute_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                'ExecuteTrajectory action server not available!'
            )
            return

        # Create execution goal
        goal = ExecuteTrajectory.Goal()

        goal.trajectory = trajectory

        self.get_logger().info(
            'Sending Cartesian trajectory for execution...'
        )

        # Send trajectory
        future = self.execute_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(
                'Cartesian trajectory execution rejected!'
            )
            return

        self.get_logger().info(
            'Trajectory accepted. Waiting for execution...'
        )

        # Wait for execution result
        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code.val == 1:

            self.get_logger().info(
                'Cartesian trajectory executed successfully!'
            )

        else:

            self.get_logger().error(
                f'Cartesian execution failed. '
                f'MoveIt error code: {result.error_code.val}'
            )


def main(args=None):

    rclpy.init(args=args)

    node = TrajectoryDrawer()

    node.test_cartesian_plan()
    
    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()