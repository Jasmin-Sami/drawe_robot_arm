#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, Float64, String
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from cv_bridge import CvBridge
import cv2
import mediapipe as mp
import json

from tf2_ros import Buffer, TransformListener, TransformException


# Update this if your serial_bridge listens on another joint command topic
JOINT_CMD_TOPIC = '/arm_controller/joint_trajectory'

JOINT_NAMES = [
    'rotating_base_joint',  # 1 finger
    'shoulder_joint',       # 2 fingers
    'forearm_joint',        # 3 fingers
    'gripper_joint',        # 4 fingers
]

JOINT_LIMITS = {
    'rotating_base_joint': (-1.5708, 1.5708),
    'shoulder_joint': (-1.5708, 1.5708),
    'forearm_joint': (-1.5708, 1.5708),
    'gripper_joint': (-1.5708, 1.5708),
}


class HandController(Node):
    def __init__(self):
        super().__init__("hand_controller")

        # TF2 (kept for displaying TCP telemetry and publishing paper_z)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.base_frame = "base_link"
        self.tcp_frame = "tcp_link"

        # Current joint positions from /joint_states
        self.current_joints = {name: 0.0 for name in JOINT_NAMES}
        self.target_joints = {name: 0.0 for name in JOINT_NAMES}
        self.has_joint_state = False

        # Mode & status variables
        self.current_status = "WAITING FOR PEN..."
        self.gripper_control_enabled = True
        self.joint_control_enabled = False
        self.control_paused = False
        self.origin_locked = False

        self.tcp_x = 0.0
        self.tcp_y = 0.0
        self.tcp_z = 0.0

        self.gripper_open = True
        self.pinch_threshold = 0.05
        self.was_pinching = False

        self.lock_hold_sec = 2.0
        self.lock_start_time = None
        self.lock_progress = 0.0
        self.last_cmd_time = self.get_clock().now().nanoseconds * 1e-9

        # Direct joint velocity scaling (rad/s)
        self.max_joint_vel = 0.6
        self.smooth_alpha = 0.25
        self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
        self.deadzone = 0.15

        # CvBridge & MediaPipe
        self.bridge = CvBridge()
        self.mp_hands = mp.solutions.hands
        self.mp_draw = mp.solutions.drawing_utils
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.6,
        )
        
        self.face_overlay = None
        self.face_overlay_time = 0.0

        # Publishers
        self.joint_pub = self.create_publisher(JointTrajectory, JOINT_CMD_TOPIC, 10)
        self.gripper_publisher = self.create_publisher(Bool, '/gripper_cmd', 10)
        self.origin_locked_publisher = self.create_publisher(
            Bool, '/hand_controller/origin_locked', 10
        )
        self.paper_z_pub = self.create_publisher(Float64, '/hand_controller/paper_z', 10)
        self.debug_pub = self.create_publisher(Image, '/hand_controller/debug_image', 10)

        # Subscribers
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )
        self.camera_subscription = self.create_subscription(
            Image, '/image_raw', self.image_callback, 10
        )
        self.state_subscription = self.create_subscription(
            String, '/task/state', self.task_change_callback, 10
        )
        
        self.face_overlay_sub = self.create_subscription(
            String, '/face_id/overlay', self.face_overlay_callback, 10
        )

        self.state = None
        self.get_logger().info("Hand Controller (Direct Joint Control) started!")

    def joint_state_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        for name in JOINT_NAMES:
            if name in positions:
                self.current_joints[name] = positions[name]
                if not self.has_joint_state:
                    self.target_joints[name] = positions[name]
        if all(name in positions for name in JOINT_NAMES):
            self.has_joint_state = True

    def reset_control_state(self):
        """Reset mode flags so hand control always works after drawing finishes."""
        self.gripper_control_enabled = True
        self.joint_control_enabled = False
        self.control_paused = False
        self.origin_locked = False
        self.lock_start_time = None
        self.lock_progress = 0.0
        self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
        self.current_status = "CONTROLLING GRIPPER..."
        # Re-sync targets to actual arm position so it never jumps on resume
        for name in JOINT_NAMES:
            self.target_joints[name] = self.current_joints[name]

    def task_change_callback(self, msg):
        new_state = msg.data
        # Whenever entering HAND CONTROL from another state (e.g., after DRAWING), reset
        if new_state == 'HAND CONTROL' and self.state != 'HAND CONTROL':
            self.get_logger().info("Entering HAND CONTROL: resetting control flags.")
            self.reset_control_state()
        self.state = new_state

    def update_hold_timer(self, now):
        if self.lock_start_time is None:
            self.lock_start_time = now
        elapsed = now - self.lock_start_time
        self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
        return self.lock_progress >= 1.0

    def reset_hold_timer(self):
        self.lock_start_time = None
        self.lock_progress = 0.0

    def image_callback(self, msg):
        if self.state != 'HAND CONTROL':
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        dt = max(0.01, min(now - self.last_cmd_time, 0.1))
        self.last_cmd_time = now

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.hands.process(rgb)

        active_label = "STOP"
        active_vel = 0.0

        if results.multi_hand_landmarks:
            hand_landmarks = results.multi_hand_landmarks[0]
            self.mp_draw.draw_landmarks(
                frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS
            )
            lm = hand_landmarks.landmark

            # 1. Thumbs up -> lock origin, publish paper_z, transition to next stage
            if self.is_thumbs_up(lm):
                self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
                self.current_status = "NEXT STAGE: FACE DETECTION..."
                if self.update_hold_timer(now):
                    self.origin_locked = True
                    self.control_paused = True
                    self.reset_hold_timer()
                    self.current_status = "FACE DETECTION"
                    self.paper_z_pub.publish(Float64(data=float(self.tcp_z)))
                    self.origin_locked_publisher.publish(Bool(data=True))

            # 2. OK sign -> toggle cleanly between GRIPPER mode and JOINT mode
            elif self.is_ok_sign(lm):
                self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
                self.current_status = (
                    "SWITCHING TO JOINT CONTROL..."
                    if self.gripper_control_enabled
                    else "SWITCHING TO GRIPPER..."
                )
                if self.update_hold_timer(now):
                    if self.gripper_control_enabled:
                        self.gripper_control_enabled = False
                        self.joint_control_enabled = True
                        self.control_paused = False
                        self.origin_locked = False
                        for name in JOINT_NAMES:
                            self.target_joints[name] = self.current_joints[name]
                        self.current_status = "JOINT CONTROL ACTIVE"
                    else:
                        self.gripper_control_enabled = True
                        self.joint_control_enabled = False
                        self.control_paused = False
                        self.current_status = "CONTROLLING GRIPPER..."
                    self.reset_hold_timer()

            # 3. Open palm -> toggle pause/unlock (can re-enable after disabling!)
            elif self.is_open_palm(lm):
                self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
                self.current_status = (
                    "UNLOCKING CONTROL..." if self.control_paused else "PAUSING CONTROL..."
                )
                if self.update_hold_timer(now):
                    self.control_paused = not self.control_paused
                    self.origin_locked = self.control_paused
                    if not self.control_paused:
                        # Sync target joints on unlock to prevent jumps
                        for name in JOINT_NAMES:
                            self.target_joints[name] = self.current_joints[name]
                        self.current_status = (
                            "JOINT CONTROL ACTIVE"
                            if self.joint_control_enabled
                            else "CONTROLLING GRIPPER..."
                        )
                    else:
                        self.current_status = "CONTROL PAUSED (PALM TO UNLOCK)"
                    self.reset_hold_timer()

            # 4. Active gripper control (when in gripper mode and not paused)
            elif self.gripper_control_enabled and not self.control_paused:
                self.reset_hold_timer()
                self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
                self.current_status = "CONTROLLING GRIPPER..."
                self.gripper_control(lm)

            # 5. Active direct joint control (when in joint mode and not paused)
            elif self.joint_control_enabled and not self.control_paused:
                if self.is_fist(lm):
                    self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
                    self.current_status = "STOPPED"
                    self.reset_hold_timer()
                else:
                    self.reset_hold_timer()
                    self.current_status = "JOINT CONTROL ACTIVE"
                    active_label, target_vels = self.compute_joint_jog(lm)
                    a = self.smooth_alpha
                    self.smooth_vel = [
                        a * nv + (1.0 - a) * ov
                        for nv, ov in zip(target_vels, self.smooth_vel)
                    ]

            else:
                self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
                self.reset_hold_timer()
                self.current_status = "CONTROL PAUSED (PALM TO UNLOCK)"
        else:
            self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
            self.reset_hold_timer()
            self.current_status = "NO HAND DETECTED"

        # Publish direct joint update if any joint velocity is non-zero
        if self.has_joint_state and any(abs(v) > 1e-4 for v in self.smooth_vel):
            for i, name in enumerate(JOINT_NAMES):
                lo, hi = JOINT_LIMITS[name]
                self.target_joints[name] = max(
                    lo, min(hi, self.target_joints[name] + self.smooth_vel[i] * dt)
                )
            self.publish_joint_targets(dt)

        label_to_idx = {'BASE': 0, 'SHOULDER': 1, 'FOREARM': 2, 'GRIPPER_J': 3}
        if active_label in label_to_idx:
            active_vel = self.smooth_vel[label_to_idx[active_label]]

        self.update_tcp_position()
        self.draw_hud(frame, active_label, active_vel)

        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        out_msg.header = msg.header
        self.debug_pub.publish(out_msg)

    def publish_joint_targets(self, dt):
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = JOINT_NAMES

        pt = JointTrajectoryPoint()
        pt.positions = [self.target_joints[name] for name in JOINT_NAMES]
        duration_sec = max(dt, 0.05)
        pt.time_from_start = Duration(
            sec=int(duration_sec),
            nanosec=int((duration_sec % 1.0) * 1e9),
        )
        traj.points.append(pt)
        self.joint_pub.publish(traj)

    def draw_hud(self, frame, label, vel):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.face_overlay is not None and (now - self.face_overlay_time) < 1.0:
            fx = self.face_overlay['x']
            fy = self.face_overlay['y']
            fw = self.face_overlay['w']
            fh = self.face_overlay['h']
            fname = self.face_overlay['name']
            fscore = self.face_overlay['score']
            fcolor = (0, 255, 0) if self.face_overlay['known'] else (0, 0, 255)
            cv2.rectangle(frame, (fx, fy), (fx + fw, fy + fh), fcolor, 2)
            cv2.putText(
                frame,
                f"{fname} ({fscore:.2f})",
                (fx, max(fy - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                fcolor,
                2,
            )
        h, w = frame.shape[:2]
        left_x = int(w * (0.5 - self.deadzone / 2))
        right_x = int(w * (0.5 + self.deadzone / 2))
        is_moving = label in ('BASE', 'SHOULDER', 'FOREARM', 'GRIPPER_J')
        line_color = (0, 255, 0) if is_moving else (120, 120, 120)
        cv2.line(frame, (left_x, 30), (left_x, h - 30), line_color, 1)
        cv2.line(frame, (right_x, 30), (right_x, h - 30), line_color, 1)

        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (w, 30), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.5, frame, 0.5, 0, frame)

        cv2.putText(frame, self.current_status, (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

        color = {
            'BASE': (255, 0, 255),
            'SHOULDER': (0, 165, 255),
            'FOREARM': (0, 255, 255),
            'GRIPPER_J': (0, 255, 0),
        }.get(label, (0, 0, 255))
        cv2.putText(frame, f"JOINT: {label} | VEL: {vel:+.3f} rad/s", (w - 300, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        if self.lock_progress > 0.0:
            bar_w = int(w * self.lock_progress)
            cv2.rectangle(frame, (0, 30), (bar_w, 38), (255, 180, 0), -1)

        cv2.rectangle(frame, (0, h - 30), (w, h), (0, 0, 0), -1)
        grip_text = f"GRIP: {'OPEN' if self.gripper_open else 'CLOSED'}"
        grip_color = (0, 255, 0) if self.gripper_open else (0, 100, 255)
        cv2.putText(frame, grip_text, (10, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, grip_color, 1)

        cv2.putText(
            frame,
            f"X: {self.tcp_x: .2f}, Y: {self.tcp_y: .2f}, Z: {self.tcp_z: .2f}",
            (w - 400, h - 10),
            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1,
        )
        cv2.putText(
            frame,
            f"LOCKED: {'YES' if self.control_paused else 'NO'}",
            (w - 150, h - 10),
            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1,
        )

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

    def compute_joint_jog(self, lm):
        raised = self.get_raised_fingers(lm)
        count = sum(raised)

        if count == 1 and raised[0]:
            label, idx = 'BASE', 0
        elif count == 2 and raised[0] and raised[1]:
            label, idx = 'SHOULDER', 1
        elif count == 3 and raised[0] and raised[1] and raised[2]:
            label, idx = 'FOREARM', 2
        elif count == 4:
            label, idx = 'GRIPPER_J', 3
        else:
            return 'STOP', [0.0, 0.0, 0.0, 0.0]

        offset = (lm[0].x - 0.5) * 2.0
        if abs(offset) < self.deadzone:
            speed = 0.0
        else:
            norm = (abs(offset) - self.deadzone) / (1.0 - self.deadzone)
            speed = self.max_joint_vel * norm * (1.0 if offset > 0 else -1.0)

        vels = [0.0, 0.0, 0.0, 0.0]
        vels[idx] = speed
        return label, vels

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
        thumb_up = (
            lm[4].y < lm[3].y - 0.04 and
            lm[4].y < lm[2].y and
            lm[4].y < lm[5].y - 0.05
        )
        return four_fingers_curled and thumb_up
    
    def face_overlay_callback(self, msg):
        if not msg.data:
            self.face_overlay = None
            return
        try:
            self.face_overlay = json.loads(msg.data)
            self.face_overlay_time = self.get_clock().now().nanoseconds * 1e-9
        except json.JSONDecodeError:
            self.face_overlay = None


def main(args=None):
    rclpy.init(args=args)
    node = HandController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()