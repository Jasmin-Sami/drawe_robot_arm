#!/usr/bin/env python3	

# Necessary imports
import rclpy
from rclpy.node import Node
import math

# Required message types
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Image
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
        self.smooth_vel = [0.0, 0.0, 0.0]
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
        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                self.mp_draw.draw_landmarks(frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
            
            lm = hand_landmarks.landmark
            
            if self.is_fist(lm):
                self.smooth_vel = [0.0, 0.0, 0.0]  # Freeze the arm when a fist is detected
                self.current_status = "STOPPED"
                self.lock_start_time = None
                self.lock_progress = 0.0
            # Handle locking gripper and origin if the lock gesture is detected
            elif self.gripper_control_enabled:
                if self.is_ok_sign(lm):
                    now = self.get_clock().now().nanoseconds * 1e-9
                    if self.lock_start_time is None:
                        self.lock_start_time = now

                    elapsed = now - self.lock_start_time
                    self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
                    self.current_status = "LOCKING GRIPPER..."
                    
                    if self.lock_progress >= 1.0:
                        self.gripper_control_enabled = False
                        self.position_control_enabled = True
                        self.lock_start_time = None
                        self.lock_progress = 0.0
                        self.current_status = "GRIPPER LOCKED, POSITION CONTROL ENABLED"
                else:
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "CONTROLLING GRIPPER..."
                    self.gripper_control(lm)  # Control gripper based on hand landmarks
                                    
                    
            elif self.position_control_enabled:
                if self.is_open_palm(lm):
                    # Freeze the arm while holding the lock gesture
                    self.smooth_vel = [0.0, 0.0, 0.0]

                    now = self.get_clock().now().nanoseconds * 1e-9
                    if self.lock_start_time is None:
                        self.lock_start_time = now
                    
                    elapsed = now - self.lock_start_time
                    self.lock_progress = min(elapsed / self.lock_hold_sec, 1.0)
                    self.current_status = "LOCKING ORIGIN..."
                    
                    if self.lock_progress >= 1.0:
                        self.origin_locked = True
                        self.lock_start_time = None
                        self.lock_progress = 0.0
                        self.current_status = "ORIGIN LOCKED"
                        # Publish the origin lock status to the coordinator node
                        lock_msg = Bool()
                        lock_msg.data = True
                        self.origin_locked_publisher.publish(lock_msg)
                    
                else:
                    # Reset the lock start time and progress if the lock gesture is not held
                    self.lock_start_time = None
                    self.lock_progress = 0.0
                    self.current_status = "CONTROLLING POSITION..."
                    # Compute the steering velocities based on hand landmarks
                    rx, ry, rz = self.compute_steering(lm)
                    for i, raw in enumerate((rx, ry, rz)):
                        self.smooth_vel[i] = (
                            self.smooth_alpha * raw + (1.0 - self.smooth_alpha) * self.smooth_vel[i]
                    )
                    
        else:
            # If no hand is detected, reset the smoothed velocities to zero
            self.smooth_vel = [0.0, 0.0, 0.0]
            self.lock_start_time = None
            self.lock_progress = 0.0
                        

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = self.base_frame
        cmd.twist.linear.x = self.smooth_vel[0] * self.max_lin_vel
        cmd.twist.linear.y = self.smooth_vel[1] * self.max_lin_vel
        cmd.twist.linear.z = self.smooth_vel[2] * self.max_lin_vel
        self.jog_publisher.publish(cmd)
        
        self.update_tcp_position()  # Update the TCP position from TF2
        self.draw_hud(frame, lm)  # Draw HUD on the frame
        
        
        # Display the camera feed in a window
        cv2.imshow("Pilot Hand Controller", frame)
        cv2.waitKey(1)
        
    def draw_hud(self, frame, lm):
        # Draw a simple HUD on the frame
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (854, 30), (0, 0, 0), -1)  # black rectangle on overlay
        alpha = 0.5  # Transparency factor
        cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0, frame)
        
        # Display the current status message on the frame
        cv2.putText(frame, self.current_status, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        
        # Telemetry strip
        cv2.rectangle(frame, (0, frame.shape[0] - 30), (frame.shape[1], frame.shape[0]), (0, 0, 0), -1)  # black rectangle for telemetry
        cv2.putText(frame, "Telemetry", (10, frame.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        # Additional telemetry information can be added here
        cv2.putText(frame, f"X: {self.tcp_x: .2f}, Y: {self.tcp_y: .2f}, Z: {self.tcp_z: .2f}", (frame.shape[1] - 400, frame.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        cv2.putText(frame, f"ORIGIN: {'LOCKED' if self.origin_locked else 'UNLOCKED'}", (frame.shape[1] - 170, frame.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        
        # Steering arrow
        if lm is not None and self.position_control_enabled:
            h, w = frame.shape[:2]
            p1 = (int(lm[5].x * w), int(lm[5].y * h))
            p2 = (int(lm[8].x * w), int(lm[8].y * h))
            cv2.arrowedLine(frame, p1, p2, (0, 255, 255), 3, tipLength=0.3)
            
        if self.lock_progress > 0.0:
            bar_w = int(frame.shape[1] * self.lock_progress)
            cv2.rectangle(frame, (0, 30), (bar_w, 38), (255, 180, 0), -1)

        grip_text = f"GRIP: {'OPEN' if self.gripper_open else 'CLOSED'}"
        grip_color = (0, 255, 0) if self.gripper_open else (0, 100, 255)
        cv2.putText(frame, grip_text, (130, frame.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, grip_color, 1)
        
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

    def compute_steering(self, lm):
        dx = lm[8].x - lm[5].x
        dz = -(lm[8].y - lm[5].y)   # invert Y so pointing UP is positive
        dy = -(lm[8].z - lm[5].z)   # invert Z so pointing TOWARD camera is positive

        mag = math.sqrt(dx*dx + dy*dy + dz*dz)
        if mag < 1e-6:
            return 0.0, 0.0, 0.0

        # Normalize to unit vector [-1.0, 1.0]
        ux, uy, uz = dx / mag, dy / mag, dz / mag

        #  Apply deadzone per axis
        def apply_deadzone(val):
            return 0.0 if abs(val) < self.deadzone else val

        return apply_deadzone(ux), apply_deadzone(uy), apply_deadzone(uz)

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
        if self.is_pinching and not self.was_pinching:
            self.gripper_open = False  # Close the gripper
            self.was_pinching = True  # Update edge detection state
        elif not self.is_pinching:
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
