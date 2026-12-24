#!/usr/bin/env python3
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
import serial
from trajectory_msgs.msg import JointTrajectory


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value

        # Order MUST match the Arduino parsing order (channels 0..4)
        self.joints = [
            'rotating_base_joint',
            'shoulder_joint',
            'forearm_joint',
            'gripper_joint',
            'left_gear_joint',
        ]

        # Starting home pose in radians
        self.home_rad = [0.0, -0.36, 1.047197, 1.396, 0.5061]
        # Reverse shoulder_joint (index 1) and gripper_joint (index 3)
        self.dir = [1.0, -1.0, 1.0, -1.0, 1.0]
        # Servo zero angles (deg) that put the real arm straight up (URDF 0 rad)
        self.zero_deg = [90.0, 70.0, 90.0, 90.0, 90.0]

        # Total reversal deadband in degrees (applied only on serial output)
        self.backlash_deg = [4.0, 0.0, 0.0, 0.0, 0.0]
        self.bl_ref_rad = list(self.home_rad)
        self.bl_dir = [0.0] * len(self.joints)
        self.bl_min_step_rad = 0.001  # ~0.06 deg threshold to latch direction

        self.current_rad = list(self.home_rad)
        self.lock = threading.Lock()

        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
            time.sleep(2.0)
            self.get_logger().info(f'Opened serial port {port} @ {baud}')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open {port}: {e}')
            raise

        self.cb_group = ReentrantCallbackGroup()

        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.arm_traj_sub = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.traj_callback,
            10,
            callback_group=self.cb_group,
        )
        self.gripper_traj_sub = self.create_subscription(
            JointTrajectory,
            '/gripper_controller/joint_trajectory',
            self.traj_callback,
            10,
            callback_group=self.cb_group,
        )
        self.timer = self.create_timer(0.02, self.publish_state, callback_group=self.cb_group)  # 50 Hz

        self.arm_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            execute_callback=self.execute_trajectory,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )
        self.gripper_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory',
            execute_callback=self.execute_trajectory,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )

        # Send initial home pose once on startup
        self.send_to_arduino()
        self.get_logger().info('SerialBridge ready (arm_controller & gripper_controller action servers active).')

    def goal_callback(self, goal_request):
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def send_to_arduino(self):
        angles_deg = []
        with self.lock:
            for i in range(len(self.joints)):
                delta = self.current_rad[i] - self.bl_ref_rad[i]
                if abs(delta) > self.bl_min_step_rad:
                    self.bl_dir[i] = 1.0 if delta > 0.0 else -1.0
                    self.bl_ref_rad[i] = self.current_rad[i]

                offset_deg = self.bl_dir[i] * (self.backlash_deg[i] / 2.0)
                deg_raw = self.zero_deg[i] + self.dir[i] * (
                    math.degrees(self.current_rad[i]) + offset_deg
                )
                if deg_raw < 0.0 or deg_raw > 180.0:
                    self.get_logger().warning(
                        f'{self.joints[i]} clamped: raw={deg_raw:.1f} deg',
                        throttle_duration_sec=1.0,
                    )
                deg = max(0.0, min(180.0, deg_raw))
                angles_deg.append(f'{deg:.2f}')

        line = ','.join(angles_deg) + '\n'
        try:
            self.ser.write(line.encode('ascii'))
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write failed: {e}')

    def traj_callback(self, msg: JointTrajectory):
        if not msg.points:
            return
        # JogBridge sends a single target point per tick
        pt = msg.points[-1]
        with self.lock:
            for name, pos in zip(msg.joint_names, pt.positions):
                if name in self.joints:
                    idx = self.joints.index(name)
                    self.current_rad[idx] = float(pos)
        self.send_to_arduino()

    def execute_trajectory(self, goal_handle):
        traj = goal_handle.request.trajectory
        joint_names = traj.joint_names
        points = traj.points

        if not points:
            goal_handle.succeed()
            res = FollowJointTrajectory.Result()
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            return res

        # Snapshot current positions as the starting point (t = 0)
        with self.lock:
            prev_rad = list(self.current_rad)
        prev_t = 0.0
        start_time = time.monotonic()

        for pt in points:
            target_t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            target_rad = list(prev_rad)
            for name, pos in zip(joint_names, pt.positions):
                if name in self.joints:
                    target_rad[self.joints.index(name)] = float(pos)

            seg_duration = max(target_t - prev_t, 1e-6)

            # Stream smoothly at 50 Hz (0.02 s)
            while True:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    res = FollowJointTrajectory.Result()
                    res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    return res

                elapsed = time.monotonic() - start_time
                if elapsed >= target_t:
                    break

                alpha = max(0.0, min(1.0, (elapsed - prev_t) / seg_duration))
                with self.lock:
                    for i in range(len(self.joints)):
                        self.current_rad[i] = (
                            (1.0 - alpha) * prev_rad[i] + alpha * target_rad[i]
                        )
                self.send_to_arduino()
                time.sleep(0.02)

            # Snap cleanly to the exact waypoint at the end of the segment
            with self.lock:
                self.current_rad = list(target_rad)
            self.send_to_arduino()

            prev_rad = list(target_rad)
            prev_t = target_t

        goal_handle.succeed()
        res = FollowJointTrajectory.Result()
        res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return res

    def publish_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            lg = self.current_rad[4]  # left_gear_joint
            msg.name = self.joints + [
                'left_jaw_joint',
                'right_gear_joint',
                'right_jaw_joint',
                'left_gripper_joint',
                'right_gripper_joint',
            ]
            msg.position = list(self.current_rad) + [-lg, -lg, -lg, lg, -lg]
        self.pub.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()