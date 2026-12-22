#!/usr/bin/env python3
import cv2
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String


class VisionViewer(Node):
    def __init__(self):
        super().__init__('vision_viewer')
        self.bridge = CvBridge()
        self.state = 'IDLE'
        self.window_name = 'Arm Vision'

        self.create_subscription(String, '/task/state', self.state_cb, 10)
        self.create_subscription(Image, '/image_raw', self.raw_cb, 10)
        self.create_subscription(Image, '/hand_controller/debug_image', self.hand_cb, 10)
        self.create_subscription(Image, '/face_id/debug_image', self.face_cb, 10)

    def state_cb(self, msg: String):
        self.state = msg.data

    def show(self, msg: Image, flip=False):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if flip:
            frame = cv2.flip(frame, 1)
        cv2.putText(frame, f'MODE: {self.state}', (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        cv2.imshow(self.window_name, frame)
        cv2.waitKey(1)

    def raw_cb(self, msg: Image):
        if self.state not in ('HAND CONTROL', 'FACE ID'):
            self.show(msg,flip=True)

    def hand_cb(self, msg: Image):
        if self.state == 'HAND CONTROL':
            self.show(msg)

    def face_cb(self, msg: Image):
        if self.state == 'FACE ID':
            self.show(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VisionViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()