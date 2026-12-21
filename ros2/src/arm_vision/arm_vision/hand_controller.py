#!/usr/bin/env python3	

# Necessary imports
import rclpy
from rclpy.node import Node
import math

# Required message types
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
# Computer vision libraries
from cv_bridge import CvBridge
import cv2
import mediapipe as mp # Mediapipe library for hand tracking
# TF2 libraries for coordinate transformations
from tf2_ros import Buffer, TransformListener, TransformException


class HandController(Node):  
    def __init__(self):
        super().__init__("hand_controller")  
        
        # Initialize TF2 buffer and listener for coordinate transformations
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Define the base frame and TCP frame for transformations
        self.base_frame = "base_link"  # Define the base frame for transformations
        self.tcp_frame = "tcp_link"  # Define the TCP frame for transformations
        
        # Initialize status variables
        self.current_status = "WAITING FOR PEN..."  # Initialize current status message
        self.gripper_control_enabled = True  # Enable gripper control by default
        self.position_control_enabled = False  # Disable position control by default until gripper control is established
        self.origin_locked = False  # Initialize origin lock status
        self.tcp_x = 0.0  # Initialize X coordinate
        self.tcp_y = 0.0  # Initialize Y coordinate
        self.tcp_z = 0.0  # Initialize Z coordinate
        self.gripper_open = True  # Initialize gripper state
        self.pinch_threshold = 0.05       # Normalized distance (tune if needed)
        self.was_pinching = False         # Tracks edge so it toggles ONCE per pinch
        self.origin_xyz = None
        self.lock_hold_sec = 2.0        # How long to hold the gesture
        self.lock_start_time = None     # None when not currently holding
        self.lock_progress = 0.0        # 0.0 -> 1.0 for the HUD bar
        
        # Initialize parameters for jog command scaling
        self.max_lin_vel = 0.08          # m/s (keep slow while testing!)
        self.smooth_alpha = 0.25         # 0.0 = frozen, 1.0 = raw/no smoothing
        self.smooth_vel = [0.0, 0.0, 0.0, 0.0]
        self.deadzone = 0.15             # ignores tiny tilts/jitters
        
        # Initialize CvBridge for converting ROS Image messages to OpenCV images
        self.bridge = CvBridge()
        
        # Initialize Mediapipe hands and drawing utilities
        self.mp_hands = mp.solutions.hands
        self.mp_draw = mp.solutions.drawing_utils
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.6,
        )

        # Initialize publishers 
        self.jog_publisher = self.create_publisher(TwistStamped, '/jog_cmd', 10)  # Publishes jog commands to servo_controller node
        self.origin_locked_publisher = self.create_publisher(Bool, '/origin_locked', 10)  # Publishes origin lock status to coordinator node
        self.gripper_publisher = self.create_publisher(Bool, '/gripper_cmd', 10) # Publishes gripper commands to servo_controller node
        self.paper_z_pub = self.create_publisher(Float64, '/vision/paper_z', 10) # Publishes the locked z height so trajectory drawing could start
        self.move_on
        
        self.get_logger().info("Hand Controller Node has been started!")  # Log info message
        
        # Initialize subscriber for camera feed
        self.camera_subscription = self.create_subscription(Image, '/image_raw', self.image_callback, 10) 
        
    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8") # Convert ROS Image message to OpenCV image
        frame = cv2.resize(frame, (854, 480))  # (width, height)
        frame = cv2.flip(frame, 1)  # 1 = horizontal (mirror view)
        
        
        # Convert the BGR image to RGB for Mediapipe processing
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.hands.process(rgb)
        
        # Draw hand landmarks on the frame
        lm = None  # Initialize landmarks variable
        axis = "STOP"     # Initalize axis
        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                self.mp_draw.draw_landmarks(frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
            
            lm = hand_landmarks.landmark
            
            # Handle gripper control
            if self.is_thumbs_up(lm):
                # Stop moving as it transitions to next phase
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
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "FACE DETECTION"
                    self.paper_z_pub.publish(Float64(data=float(self.tcp_z)))
                    # Publish the origin lock status to the coordinator node
                    next_stage= Bool()
                    next_stage.data = True
                    self.next_stage_pub.publish(next_stage)
            if self.gripper_control_enabled:
                if self.is_ok_sign(lm):
                    now = self.get_clock().now().nanoseconds * 1e-9
                    if self.lock_start_time is None:
                        self.lock_start_time = now

                    elapsed = now - self.lock_start_time
                    self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
                    self.current_status = "LOCKING GRIPPER..." if self.gripper_control_enabled == False else self.current_status = "UNLOCKING GRIPPER"
                    
                    if self.lock_progress >= 1.0:
                        self.gripper_control_enabled != self.gripper_control_enabled
                        self.position_control_enabled != self.gripper_control_enabled
                        self.lock_start_time = None
                        self.lock_progress = 0.0
                        self.current_status = "GRIPPER LOCKED" if self.gripper_control_enabled == False else self.current_status = "GRIPPER UNLOCKED"
                else:
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "CONTROLLING GRIPPER..."
                    self.gripper_control(lm)  # Control gripper based on hand landmarks
            # Handle postition control
            elif self.position_control_enabled:
                if self.is_open_palm(lm):
                    # Freeze the arm while holding the lock gesture
                    self.smooth_vel = [0.0, 0.0, 0.0, 0.0]

                    now = self.get_clock().now().nanoseconds * 1e-9
                    if self.lock_start_time is None:
                        self.lock_start_time = now
                    
                    elapsed = now - self.lock_start_time
                    self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
                    self.current_status = "LOCKING ORIGIN..." if self.origin_locked==False else self.current_status = "UNLOCKING ORIGIN..."
                    
                    if self.lock_progress >= 1.0:
                        self.origin_locked != self.origin_locked
                        self.position_control_enabled != self.position_control_enabled
                        self.lock_start_time = None
                        self.lock_progress = 0.0
                        self.current_status = "ORIGIN LOCKED" if self.origin_locked==False else self.current_status = "CONTROLLING POSITION..."
                        # Publish the origin lock status to the coordinator node
                        lock_msg = Bool()
                        lock_msg.data = self.origin_locked
                        self.origin_locked_publisher.publish(lock_msg)
                elif self.is_fist(lm):
                    self.smooth_vel = [0.0, 0.0, 0.0, 0.0]  # Freeze the arm when a fist is detected
                    self.current_status = "STOPPED"
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                else:
                    # Reset the lock start time and progress if the lock gesture is not held
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "CONTROLLING POSITION..."
                    # Compute the steering velocities based on hand landmarks
                    axis, vx, vy, vz, wz = self.compute_axis_jog(lm)
                    a = self.smooth_alpha
                    self.smooth_vel = [
                    a * vx + (1 - a) * self.smooth_vel[0],
                    a * vy + (1 - a) * self.smooth_vel[1],
                    a * vz + (1 - a) * self.smooth_vel[2],
                    a * wz + (1 - a) * self.smooth_vel[3],
                    ]
        else:
            # If no hand is detected, reset the smoothed velocities to zero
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
        
        vel = self.smooth_vel[{'X': 0, 'Y': 1, 'Z': 2, 'BASE': 3}[axis]] if axis in ('X', 'Y', 'Z', 'BASE') else 0.0
        
        self.update_tcp_position()  # Update the TCP position from TF2
        self.draw_hud(frame, axis, vel)  # Draw HUD on the frame
        
        
        # Display the camera feed in a window
        cv2.imshow("DRAW-E Vision", frame)
        cv2.waitKey(1)
        
    def draw_hud(self, frame, axis, vel):
        h, w = frame.shape[:2]
        deadzone = self.deadzone
        # 1. Center deadzone guide lines (only highlight when an axis is active)
        left_x = int(w * (0.5 - deadzone / 2))
        right_x = int(w * (0.5 + deadzone / 2))
        line_color = (0, 255, 0) if axis in ('X', 'Y', 'Z', 'BASE') else (120, 120, 120)
        cv2.line(frame, (left_x, 30), (left_x, h - 30), line_color, 1)
        cv2.line(frame, (right_x, 30), (right_x, h - 30), line_color, 1)

        # 2. Top status bar (semi-transparent)
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (w, 30), (0, 0, 0), -1)
        alpha = 0.5
        cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0, frame)

        # Current status (left)
        cv2.putText(frame, self.current_status, (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

        # Active axis & velocity (right side of top bar)
        axis_color = {
            'X': (0, 165, 255),   # orange
            'Y': (0, 255, 255),   # yellow
            'Z': (0, 255, 0),     # green
            'BASE': (255, 0, 255) # magenta
        }.get(axis, (0, 0, 255))  # red for STOP / IDLE
        unit = "rad/s" if axis == 'BASE' else "m/s"
        axis_text = f"AXIS: {axis} | VEL: {vel:+.3f} {unit}"
        cv2.putText(frame, axis_text, (w - 280, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, axis_color, 2)

        # 3. Lock progress bar (just under top bar)
        if self.lock_progress > 0.0:
            bar_w = int(w * self.lock_progress)
            cv2.rectangle(frame, (0, 30), (bar_w, 38), (255, 180, 0), -1)

        # 4. Bottom telemetry strip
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
            # rclpy.time.Time() grabs the latest available transform
            t = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.tcp_frame,
                rclpy.time.Time()
            )
            self.tcp_x = t.transform.translation.x
            self.tcp_y = t.transform.translation.y
            self.tcp_z = t.transform.translation.z
            return True
        except TransformException as ex:
            self.get_logger().warn(f"Waiting for TF ({self.base_frame} -> {self.tcp_frame}): {ex}", throttle_duration_sec=2.0)
            return False

    def get_raised_fingers(self, lm):
        # Returns a list of 4 booleans: [index, middle, ring, pinky].
        tips = [8, 12, 16, 20]
        pips = [6, 10, 14, 18]
        return [lm[tip].y < lm[pip].y for tip, pip in zip(tips, pips)]
    
    def compute_axis_jog(self, lm):
        raised = self.get_raised_fingers(lm)
        count = sum(raised)

        # Select axis from finger count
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
        
        offset = (lm[0].x - 0.5) * 2.0  # range [-1.0, 1.0]
        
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
            vz = speed * 0.9    # Scale so it is slower to avoid slamming and for more percise control
        elif axis == 'BASE':
            wz = speed * 7.5

        return axis, vx, vy, vz, wz

    def is_pinching(self, lm):
        # Calculate the distance between the thumb tip (landmark 4) and index finger tip (landmark 8)
        thumb_tip = lm[4]
        index_tip = lm[8]
        distance = math.sqrt(
            (thumb_tip.x - index_tip.x) ** 2 +
            (thumb_tip.y - index_tip.y) ** 2 +
            (thumb_tip.z - index_tip.z) ** 2
        )

        # Check if the distance is below the pinch threshold
        is_pinching = distance < self.pinch_threshold
        
        return is_pinching

    def gripper_control(self, lm):
        # Toggle gripper state only on the edge of pinching
        pinching = self.is_pinching(lm)
        if pinching and not self.was_pinching:
            self.gripper_open = False  # Close the gripper
            self.was_pinching = True  # Update edge detection state
        elif not pinching:
            self.was_pinching = False  # Reset edge detection when not pinching
            self.gripper_open = True  # Open the gripper
            
        # Publish the new gripper state
        gripper_msg = Bool()
        gripper_msg.data = self.gripper_open
        self.gripper_publisher.publish(gripper_msg)

    def is_open_palm(self, lm):
        # All 4 fingers extended: tip (y) is ABOVE its middle joint (PIP)
        # (In image coordinates, smaller y = higher up)
        fingers_up = (
            lm[8].y  < lm[6].y and   # Index
            lm[12].y < lm[10].y and  # Middle
            lm[16].y < lm[14].y and  # Ring
            lm[20].y < lm[18].y      # Pinky
        )
        # Thumb extended away from the palm (x-distance to wrist > knuckle)
        thumb_out = abs(lm[4].x - lm[17].x) > abs(lm[3].x - lm[17].x)
        return fingers_up and thumb_out
    
    def is_fist(self, lm):
        # All 4 fingers curled: tip (y) is BELOW its middle joint (PIP)
        # (In image coordinates, larger y = lower down)
        return (
            lm[8].y  > lm[6].y and   # Index
            lm[12].y > lm[10].y and  # Middle
            lm[16].y > lm[14].y and  # Ring
            lm[20].y > lm[18].y      # Pinky
        )
        
    def is_ok_sign(self, lm):
        # Thumb + index pinched
        pinched = self.is_pinching(lm)

        # Middle, ring, and pinky extended (tip above PIP joint)
        other_three_up = (
            lm[12].y < lm[10].y and  # Middle
            lm[16].y < lm[14].y and  # Ring
            lm[20].y < lm[18].y      # Pinky
        )
        return pinched and other_three_up
    
    def is_thumbs_up(self, lm):
        # All 4 fingers curled like a fist (tip y BELOW PIP joint y)
        four_fingers_curled = (
            lm[8].y  > lm[6].y and   # Index
            lm[12].y > lm[10].y and  # Middle
            lm[16].y > lm[14].y and  # Ring
            lm[20].y > lm[18].y      # Pinky
        )
        # Thumb pointing UP (tip y ABOVE its IP joint AND above the index knuckle)
        thumb_up = (
            lm[4].y < lm[3].y and
            lm[4].y < lm[5].y
        )
        return four_fingers_curled and thumb_up
    
# Main function to run the node
def main(args=None):
    rclpy.init(args=args)         # Initialize ROS 2
    node = HandController()         # Create an instance of your node
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

# Standard Python entry point check
if __name__ == "__main__":
    main()
