#!/usr/bin/env python3	

import rclpy                      # Import ROS 2 Python client library
from rclpy.node import Node       # Import the base Node class
from std_msgs.msg import String   # Import standard String message type 

class TaskCoordinator(Node):  
    def __init__(self):
        super().__init__("task_coordinator")  


# Main function to run the node
def main(args=None):
    rclpy.init(args=args)         # Initialize ROS 2
    node = TaskCoordinator()         # Create an instance of your node
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# Standard Python entry point check
if __name__ == "__main__":
    main()
