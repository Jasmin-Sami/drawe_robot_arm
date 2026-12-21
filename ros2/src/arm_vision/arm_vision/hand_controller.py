#!/usr/bin/env python3

# Necessary imports
import math
import rclpy
from rclpy.node import Node

# Required message types
from std_msgs.msg import Bool, Float64, String
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Image

# Computer vision libraries
from cv_bridge import CvBridge
import cv2
import mediapipe as mp

# TF2 libraries for coordinate transformations
from tf2_ros import Buffer, TransformListener, TransformException


class HandController(Node):
    def __init__(self):
        super().__init__("hand_controller")

        # Initialize TF2 buffer and listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Define frames
        self.base_frame = "base_link"
        self.tcp_frame = "tcp_link"

        # Status variables
        self.current_status = "WAITING FOR PEN..."
        self.gripper_control_enabled = True
        self.position_control_enabled = False
        self.origin_locked = False
        self.tcp_x = 0.0
        self.tcp_y = 0.0
        self.tcp_z = 0.0
        self.gripper_open = True
        self.pinch_threshold = 0.05
        self.was_pinching = False
        self.origin_xyz = None
        self.lock_hold_sec = 2.0
        self.lock_start_time = None
        self.lock_progress = 0.0

        # Jog command scaling
        self.max_lin_vel = 0.08
        self.smooth_alpha = 0.25
        self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
        self.deadzone = 0.15

        # CvBridge
        self.bridge = CvBridge()

        # MediaPipe hands
        self.mp_hands = mp.solutions.hands
        self.mp_draw = mp.solutions.drawing_utils
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.6,
        )

        # Publishers
        ## Motion publishers
        self.jog_publisher = self.create_publisher(TwistStamped, '/jog_cmd', 10)
        self.gripper_publisher = self.create_publisher(Bool, '/gripper_cmd', 10)
        
        ## Status publishers
        self.origin_locked_publisher = self.create_publisher(Bool, '/hand_controller/origin_locked', 10)
        self.paper_z_pub = self.create_publisher(Float64, '/hand_controller/paper_z', 10)
        
        ## Frame publisher
        self.debug_pub = self.create_publisher(Image, '/hand_controller/debug_image', 10)

        self.get_logger().info("Hand Controller Node has been started!")

        # Camera subscriber
        self.camera_subscription = self.create_subscription(
            Image, '/image_raw', self.image_callback, 10
        )
        
        # State subscriber & variable
        self.state_subscription = self.create_subscription(String, '/task/state', self.task_change_callback, 10)
        self.state = None
        
    def task_change_callback(self, msg):
        self.state = msg.data   # Get status from task coordinator

    def image_callback(self, msg):
        # Work only if current state is FACE ID
        if not self.state == 'HAND CONTROL':
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        frame = cv2.flip(frame, 1)

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.hands.process(rgb)

        axis = "STOP"
        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                self.mp_draw.draw_landmarks(
                    frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS
                )

            lm = hand_landmarks.landmark

            # 1. Thumbs up -> transition to face detection
            if self.is_thumbs_up(lm):
                self.smooth_vel = [0.0, 0.0, 0.0, 0.0]

                now = self.get_clock().now().nanoseconds * 1e-9
                if self.lock_start_time is None:
                    self.lock_start_time = now

                elapsed = now - self.lock_start_time
                self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
                self.current_status = "NEXT STAGE: FACE DETECTION..."

                if self.lock_progress >= 1.0:
                    self.position_control_enabled = False
                    self.gripper_control_enabled = False
                    self.origin_locked = True
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "FACE DETECTION"
                    self.paper_z_pub.publish(Float64(data=float(self.tcp_z)))
                    self.origin_locked_publisher.publish(Bool(data=True))

            # 2. Gripper control
            elif self.gripper_control_enabled:
                if self.is_ok_sign(lm):
                    now = self.get_clock().now().nanoseconds * 1e-9
                    if self.lock_start_time is None:
                        self.lock_start_time = now

                    elapsed = now - self.lock_start_time
                    self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
                    if self.gripper_control_enabled:
                        self.current_status = "LOCKING GRIPPER..."
                    else:
                        self.current_status = "UNLOCKING GRIPPER..."

                    if self.lock_progress >= 1.0:
                        self.gripper_control_enabled = not self.gripper_control_enabled
                        self.position_control_enabled = not self.gripper_control_enabled
                        self.lock_start_time = None
                        self.lock_progress = 0.0
                        if self.gripper_control_enabled:
                            self.current_status = "CONTROLLING GRIPPER..."
                        else:
                            self.current_status = "GRIPPER LOCKED"
                else:
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "CONTROLLING GRIPPER..."
                    self.gripper_control(lm)

            # 3. Position control
            elif self.position_control_enabled:
                if self.is_open_palm(lm):
                    self.smooth_vel = [0.0, 0.0, 0.0, 0.0]

                    now = self.get_clock().now().nanoseconds * 1e-9
                    if self.lock_start_time is None:
                        self.lock_start_time = now

                    elapsed = now - self.lock_start_time
                    self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
                    if self.position_control_enabled:
                        self.current_status = "LOCKING ORIGIN..."
                    else:
                        self.current_status = "UNLOCKING ORIGIN..."

                    if self.lock_progress >= 1.0:
                        self.origin_locked = not self.origin_locked
                        self.position_control_enabled = not self.position_control_enabled
                        self.lock_start_time = None
                        self.lock_progress = 0.0
                        if self.position_control_enabled:
                            self.current_status = "CONTROLLING POSITION..."
                        else:
                            self.current_status = "POSITION LOCKED"
                elif self.is_fist(lm):
                    self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
                    self.current_status = "STOPPED"
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                else:
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "CONTROLLING POSITION..."
                    axis, vx, vy, vz, wz = self.compute_axis_jog(lm)
                    a = self.smooth_alpha
                    self.smooth_vel = [
                        a * vx + (1 - a) * self.smooth_vel[0],
                        a * vy + (1 - a) * self.smooth_vel[1],
                        a * vz + (1 - a) * self.smooth_vel[2],
                        a * wz + (1 - a) * self.smooth_vel[3],
                    ]
        else:
            self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
            self.lock_start_time = None
            self.lock_progress = 0.0
            self.current_status = "STOPPED"

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = self.base_frame
        cmd.twist.linear.x = self.smooth_vel[0]
        cmd.twist.linear.y = self.smooth_vel[1]
        cmd.twist.linear.z = self.smooth_vel[2]
        cmd.twist.angular.z = self.smooth_vel[3]
        self.jog_publisher.publish(cmd)

        vel = (
            self.smooth_vel[{'X': 0, 'Y': 1, 'Z': 2, 'BASE': 3}[axis]]
            if axis in ('X', 'Y', 'Z', 'BASE')
            else 0.0
        )

        self.update_tcp_position()
        self.draw_hud(frame, axis, vel)

        # Publish annotated frame (replaces cv2.imshow)
        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        out_msg.header = msg.header
        self.debug_pub.publish(out_msg)

    def draw_hud(self, frame, axis, vel):
        h, w = frame.shape[:2]
        deadzone = self.deadzone
        left_x = int(w * (0.5 - deadzone / 2))
        right_x = int(w * (0.5 + deadzone / 2))
        line_color = (0, 255, 0) if axis in ('X', 'Y', 'Z', 'BASE') else (120, 120, 120)
        cv2.line(frame, (left_x, 30), (left_x, h - 30), line_color, 1)
        cv2.line(frame, (right_x, 30), (right_x, h - 30), line_color, 1)

        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (w, 30), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.5, frame, 0.5, 0, frame)

        cv2.putText(frame, self.current_status, (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

        axis_color = {
            'X': (0, 165, 255),
            'Y': (0, 255, 255),
            'Z': (0, 255, 0),
            'BASE': (255, 0, 255),
        }.get(axis, (0, 0, 255))
        unit = "rad/s" if axis == 'BASE' else "m/s"
        axis_text = f"AXIS: {axis} | VEL: {vel:+.3f} {unit}"
        cv2.putText(frame, axis_text, (w - 280, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, axis_color, 2)

        if self.lock_progress > 0.0:
            bar_w = int(w * self.lock_progress)
            cv2.rectangle(frame, (0, 30), (bar_w, 38), (255, 180, 0), -1)

        cv2.rectangle(frame, (0, h - 30), (w, h), (0, 0, 0), -1)
        cv2.putText(frame, "Telemetry", (10, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

        grip_text = f"GRIP: {'OPEN' if self.gripper_open else 'CLOSED'}"
        grip_color = (0, 255, 0) if self.gripper_open else (0, 100, 255)
        cv2.putText(frame, grip_text, (110, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, grip_color, 1)

        cv2.putText(frame, f"X: {self.tcp_x: .2f}, Y: {self.tcp_y: .2f}, Z: {self.tcp_z: .2f}",
                    (w - 400, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        cv2.putText(frame, f"ORIGIN: {'LOCKED' if self.origin_locked else 'UNLOCKED'}",
                    (w - 170, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

    def update_tcp_position(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.base_frame, self.tcp_frame, rclpy.time.Time()
            )
            self.tcp_x = t.transform.translation.x
            self.tcp_y = t.transform.translation.y
            self.tcp_z = t.transform.translation.z
            return True
        except TransformException as ex:
            self.get_logger().warn(
                f"Waiting for TF ({self.base_frame} -> {self.tcp_frame}): {ex}",
                throttle_duration_sec=2.0,
            )
            return False

    def get_raised_fingers(self, lm):
        tips = [8, 12, 16, 20]
        pips = [6, 10, 14, 18]
        return [lm[tip].y < lm[pip].y for tip, pip in zip(tips, pips)]

    def compute_axis_jog(self, lm):
        raised = self.get_raised_fingers(lm)
        count = sum(raised)

        if count == 1 and raised[0]:
            axis = 'X'
        elif count == 2 and raised[0] and raised[1]:
            axis = 'Y'
        elif count == 3 and raised[0] and raised[1] and raised[2]:
            axis = 'Z'
        elif count == 4:
            axis = 'BASE'
        else:
            return 'STOP', 0.0, 0.0, 0.0, 0.0

        offset = (lm[0].x - 0.5) * 2.0

        if abs(offset) < self.deadzone:
            speed = 0.0
        else:
            norm = (abs(offset) - self.deadzone) / (1.0 - self.deadzone)
            speed = self.max_lin_vel * norm * (1.0 if offset > 0 else -1.0)

        vx, vy, vz, wz = 0.0, 0.0, 0.0, 0.0
        if axis == 'X':
            vx = speed
        elif axis == 'Y':
            vy = speed
        elif axis == 'Z':
            vz = speed * 0.9
        elif axis == 'BASE':
            wz = speed * 7.5

        return axis, vx, vy, vz, wz

    def is_pinching(self, lm):
        thumb_tip = lm[4]
        index_tip = lm[8]
        distance = math.sqrt(
            (thumb_tip.x - index_tip.x) ** 2 +
            (thumb_tip.y - index_tip.y) ** 2 +
            (thumb_tip.z - index_tip.z) ** 2
        )
        return distance < self.pinch_threshold

    def gripper_control(self, lm):
        pinching = self.is_pinching(lm)
        if pinching and not self.was_pinching:
            self.gripper_open = False
            self.was_pinching = True
        elif not pinching:
            self.was_pinching = False
            self.gripper_open = True

        self.gripper_publisher.publish(Bool(data=self.gripper_open))

    def is_open_palm(self, lm):
        fingers_up = (
            lm[8].y < lm[6].y and
            lm[12].y < lm[10].y and
            lm[16].y < lm[14].y and
            lm[20].y < lm[18].y
        )
        thumb_out = abs(lm[4].x - lm[17].x) > abs(lm[3].x - lm[17].x)
        return fingers_up and thumb_out

    def is_fist(self, lm):
        return (
            lm[8].y > lm[6].y and
            lm[12].y > lm[10].y and
            lm[16].y > lm[14].y and
            lm[20].y > lm[18].y
        )

    def is_ok_sign(self, lm):
        pinched = self.is_pinching(lm)
        other_three_up = (
            lm[12].y < lm[10].y and
            lm[16].y < lm[14].y and
            lm[20].y < lm[18].y
        )
        return pinched and other_three_up

    def is_thumbs_up(self, lm):
        four_fingers_curled = (
            lm[8].y > lm[6].y and
            lm[12].y > lm[10].y and
            lm[16].y > lm[14].y and
            lm[20].y > lm[18].y
        )
        # Thumb tip clearly above IP joint, MCP joint, AND index MCP
        thumb_up = (
            lm[4].y < lm[3].y - 0.04 and
            lm[4].y < lm[2].y and
            lm[4].y < lm[5].y - 0.05
        )
        return four_fingers_curled and thumb_up


def main(args=None):
    rclpy.init(args=args)
    node = HandController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()