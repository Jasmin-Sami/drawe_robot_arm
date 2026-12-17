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
        self.current_status = "Waiting for pen..."  # Initialize current status message
        self.origin_locked = False  # Initialize origin lock status
        self.tcp_x = 0.0  # Initialize X coordinate
        self.tcp_y = 0.0  # Initialize Y coordinate
        self.tcp_z = 0.0  # Initialize Z coordinate
        self.gripper_open = True  # Initialize gripper state
        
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

        # Initialize publishers for jog commands and origin lock status
        self.jog_publisher = self.create_publisher(TwistStamped, '/jog_cmd', 10)  # Publishes jog commands to servo_controller node
        self.origin_locked_publisher = self.create_publisher(Bool, '/origin_locked', 10)  # Publishes origin lock status to coordinator node
        
        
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
            
            rx, ry, rz = self.compute_steering(lm)
            for i, raw in enumerate((rx, ry, rz)):
                self.smooth_vel[i] = (
                    self.smooth_alpha * raw + (1.0 - self.smooth_alpha) * self.smooth_vel[i]
                )
                
        else:
            # If no hand is detected, reset the smoothed velocities to zero
            self.smooth_vel = [0.0, 0.0, 0.0]
            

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
        if lm is not None:
            h, w = frame.shape[:2]
            p1 = (int(lm[5].x * w), int(lm[5].y * h))
            p2 = (int(lm[8].x * w), int(lm[8].y * h))
            cv2.arrowedLine(frame, p1, p2, (0, 255, 255), 3, tipLength=0.3)
        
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
