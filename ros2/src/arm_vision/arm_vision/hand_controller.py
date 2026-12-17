#!/usr/bin/env python3	

import rclpy                      # Import ROS 2 Python client library
from rclpy.node import Node       # Import the base Node class
from std_msgs.msg import String   # Import standard String message type 

import cv2


class HandController(Node):  
    def __init__(self):
        super().__init__("hand_controller")  

        ##### You can add publishers, subscribers, timers... here ######
        # Publisher: <Data type, Topic Name, Queue Size>
        self.publisher_ = self.create_publisher(String, '/jog_cmd', 10) 
        self.publisher_ = self.create_publisher(String, '/origin_locked', 10)
        self.get_logger().info("Hand Controller Node has been started!")  # Log info message
        self.timer = self.create_timer(1.0, self.timer_callback)




# Main function to run the node
def main(args=None):
    rclpy.init(args=args)         # Initialize ROS 2
    node = HandController()         # Create an instance of your node
    rclpy.spin(node)              # Keep the node running to process callbacks
    rclpy.shutdown()              # Shutdown ROS 2 cleanly when done


# Standard Python entry point check
if __name__ == "__main__":
    main()
