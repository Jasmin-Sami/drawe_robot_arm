#!/usr/bin/env python3	

import rclpy                      # Import ROS 2 Python client library
from rclpy.node import Node       # Import the base Node class
# Import useful message types
from std_msgs.msg import String   
from std_msgs.msg import Bool

class TaskCoordinator(Node):  
    def __init__(self):
        super().__init__("task_coordinator")  
        
        self.state = 'HAND CONTROL'
        
        # Publishers
        self.task_state_pub = self.create_publisher(String, '/task/state', 10)
        self.timer = self.create_timer(0.5, self.publish_state)
        
        # Subscribers
        self.origin_locked_sub = self.create_subscription(Bool, '/hand_controller/origin_locked', self.control_done_callback, 10)
        self.face_detected_sub  = self.create_subscription(Bool, '/face_id/face_detected', self.face_detection_callback, 10)
        self.drawing_complete_sub = self.create_subscription(Bool, '/drawer/drawing_complete', self.drawing_complete_callback, 10)
    
    def publish_state(self):
        self.task_state_pub.publish(String(data=self.state))    
    
    def control_done_callback(self, msg: Bool):
        if not msg.data:
            return
        self.state = 'FACE ID'
        self.get_logger().info("ORIGIN LOCKED: FACIAL IDENTIFICATION ENABLED")
        self.task_state_pub.publish(String(data=self.state))
    
    def face_detection_callback(self, msg: Bool):
        if not msg.data:
            return
        self.state = 'DRAWING'
        self.get_logger().info("FACE IDENTIFIED: DRAWING STARTED")
        self.task_state_pub.publish(String(data=self.state))
    
    def drawing_complete_callback(self, msg: Bool):
        if not msg.data:
            return
        self.state = 'HAND CONTROL'
        self.get_logger().info("DRAWING COMPLETE: CONTROL RE-ENABLED")
        self.task_state_pub.publish(String(data=self.state))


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
