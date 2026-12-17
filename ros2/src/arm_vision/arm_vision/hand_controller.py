#!/usr/bin/env python3	

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import cv2


class HandController(Node):  
    def __init__(self):
        super().__init__("hand_controller")  
        self.bridge = CvBridge()

        # Initialize publishers for jog commands and origin lock status
        self.jog_publisher = self.create_publisher(TwistStamped, '/jog_cmd', 10)  # Publishes jog commands to servo_controller node
        self.origin_locked_publisher = self.create_publisher(Bool, '/origin_locked', 10)  # Publishes origin lock status to coordinator node
        
        
        self.get_logger().info("Hand Controller Node has been started!")  # Log info message
        
        # Initialize subscriber for camera feed
        self.camera_subscription = self.create_subscription(Image, '/image_raw', self.image_callback, 10) # Subscribe to the '/image_raw' topic
        
        
        
    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        cv2.imshow("Pilot Hand Controller", frame)
        cv2.waitKey(1)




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
