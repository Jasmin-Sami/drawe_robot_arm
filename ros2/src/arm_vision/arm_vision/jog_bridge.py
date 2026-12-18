#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from tf2_ros import Buffer, TransformListener, TransformException


class JogBridge(Node):
    def __init__(self):
        super().__init__('jog_bridge')
        
        # Gripper Control
        self.gripper_joint = 'left_gear_joint' 
        self.gripper_open_pos = 0.518           # radians for OPEN
        self.gripper_closed_pos = -0.212          # radians for CLOSED
        self.last_gripper_state = None

        self.gripper_pub = self.create_publisher(
            JointTrajectory, '/gripper_controller/joint_trajectory', 10
        )
        self.create_subscription(Bool, '/gripper_cmd', self.gripper_cb, 10)

        # Arm Control
        self.arm_joints = [
            'rotating_base_joint',
            'shoulder_joint',
            'forearm_joint',
            'gripper_joint',
        ]
        self.group_name = 'arm'          # match your SRDF planning group name
        self.base_frame = 'base_link'
        self.tcp_frame = 'tcp_link'

        self.latest_cmd = TwistStamped()
        self.latest_joint_state = None
        self.ik_in_flight = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.arm_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )

        self.create_subscription(TwistStamped, '/jog_cmd', self.jog_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.js_cb, 10)

        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')

        self.dt = 0.1
        self.create_timer(self.dt, self.control_loop)

        self.get_logger().info('Jog Bridge ready for 4-DOF arm!')

    def gripper_cb(self, msg: Bool):
        # Only send a trajectory when the state actually changes
        if msg.data == self.last_gripper_state:
            return
        self.last_gripper_state = msg.data

        traj = JointTrajectory()
        traj.joint_names = [self.gripper_joint]
        pt = JointTrajectoryPoint()
        pt.positions = [self.gripper_open_pos if msg.data else self.gripper_closed_pos]
        pt.time_from_start = Duration(seconds=0.5).to_msg()
        traj.points.append(pt)
        self.gripper_pub.publish(traj)
    
    def js_cb(self, msg):
        self.latest_joint_state = msg

    def jog_cb(self, msg):
        self.latest_cmd = msg

    def control_loop(self):
        if self.latest_joint_state is None:
            return

        wz = self.latest_cmd.twist.angular.z
        if abs(wz) > 1e-4:
            name_to_pos = dict(zip(
                self.latest_joint_state.name,
                self.latest_joint_state.position
            ))
            if all(j in name_to_pos for j in self.arm_joints):
                traj = JointTrajectory()
                traj.joint_names = self.arm_joints
                pt = JointTrajectoryPoint()
                positions = [name_to_pos[j] for j in self.arm_joints]
                positions[0] += wz * self.dt  # index 0 = 'rotating_base_joint'
                pt.positions = positions
                pt.time_from_start = Duration(seconds=self.dt * 1.5).to_msg()
                traj.points.append(pt)
                self.arm_pub.publish(traj)
            return
        vx = self.latest_cmd.twist.linear.x
        vy = self.latest_cmd.twist.linear.y
        vz = self.latest_cmd.twist.linear.z

        if abs(vx) < 1e-4 and abs(vy) < 1e-4 and abs(vz) < 1e-4:
            return
        if self.ik_in_flight or self.latest_joint_state is None:
            return
        if not self.ik_client.service_is_ready():
            self.get_logger().warn('Waiting for /compute_ik...', throttle_duration_sec=2.0)
            return

        try:
            t = self.tf_buffer.lookup_transform(
                self.base_frame, self.tcp_frame, rclpy.time.Time()
            )
        except TransformException:
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group_name
        req.ik_request.ik_link_name = self.tcp_frame
        req.ik_request.robot_state.joint_state = self.latest_joint_state
        req.ik_request.pose_stamped.header.frame_id = self.base_frame
        req.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()

        req.ik_request.pose_stamped.pose.position.x = t.transform.translation.x + vx * self.dt
        req.ik_request.pose_stamped.pose.position.y = t.transform.translation.y + vy * self.dt
        req.ik_request.pose_stamped.pose.position.z = t.transform.translation.z + vz * self.dt
        req.ik_request.pose_stamped.pose.orientation = t.transform.rotation
        req.ik_request.timeout = Duration(seconds=0.05).to_msg()

        self.ik_in_flight = True
        future = self.ik_client.call_async(req)
        future.add_done_callback(self.ik_done_cb)

    def ik_done_cb(self, future):
        self.ik_in_flight = False
        try:
            res = future.result()
        except Exception:
            return

        if res.error_code.val != 1:
            return

        name_to_pos = dict(zip(
            res.solution.joint_state.name,
            res.solution.joint_state.position
        ))

        traj = JointTrajectory()
        traj.joint_names = self.arm_joints
        pt = JointTrajectoryPoint()
        pt.positions = [name_to_pos[j] for j in self.arm_joints]
        pt.time_from_start = Duration(seconds=self.dt * 1.5).to_msg()
        traj.points.append(pt)
        self.arm_pub.publish(traj)


def main(args=None):
    rclpy.init(args=args)
    node = JogBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()