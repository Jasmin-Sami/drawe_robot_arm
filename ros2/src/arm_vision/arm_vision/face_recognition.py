#!/usr/bin/env python3

import os
import cv2
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory


class FaceRecognition(Node):

    def __init__(self):
        super().__init__('face_id_node')

        # Paths
        base = get_package_share_directory('arm_vision')

        models = os.path.join(base, 'models')
        references = os.path.join(base, 'references')

        # Load YuNet and SFace
        self.detector = cv2.FaceDetectorYN.create(
            os.path.join(models, 'yunet.onnx'),
            "",
            (320, 320),
            0.8,
            0.3,
            5000
        )

        self.recognizer = cv2.FaceRecognizerSF.create(
            os.path.join(models, 'sface.onnx'),
            ""
        )

        self.threshold = 0.363

        # Prevent sending the same person's letter repeatedly
        self.last_sent_name = None

        # Reference images
        self.names = [
            'Mohamed',
            'Abdelrahman',
            'Karma',
            'Jasmin',
            'Omar'
        ]

        self.features = {}

        for name in self.names:

            path = os.path.join(references, name + '.jpeg')
            image = cv2.imread(path)

            if image is None:
                self.get_logger().error(f"Cannot load {path}")
                continue

            face = self.detect_face(image)

            if face is None:
                self.get_logger().error(f"No face found in {name}")
                continue

            aligned = self.recognizer.alignCrop(image, face)
            self.features[name] = self.recognizer.feature(aligned)

            self.get_logger().info(f"Loaded {name}")

        if not self.features:
            raise RuntimeError("No reference images loaded!")

        # ROS 2
        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image, '/image_raw', self.callback, 10
        )

        self.letter_pub = self.create_publisher(
            String, '/face_id/letter', 10
        )

        self.face_detected_pub = self.create_publisher(
            Bool, '/face_id/face_detected', 10
        )

        self.image_pub = self.create_publisher(
            Image, '/face_id/image_annotated', 10
        )

        # State subscriber & variable
        self.state_subscription = self.create_subscription(
            String, '/task/state', self.task_change_callback, 10
        )
        self.state = None

        self.get_logger().info("Face recognition is running!")

    def task_change_callback(self, msg):
        self.state = msg.data

    # Face detection
    def detect_face(self, image):

        h, w = image.shape[:2]

        # Padding to avoid YuNet shape mismatch
        new_w = ((w + 31) // 32) * 32
        new_h = ((h + 31) // 32) * 32

        padded = cv2.copyMakeBorder(
            image, 0, new_h - h, 0, new_w - w,
            cv2.BORDER_CONSTANT, value=(0, 0, 0)
        )

        self.detector.setInputSize((new_w, new_h))

        _, faces = self.detector.detect(padded)

        if faces is None:
            return None

        return max(faces, key=lambda f: f[2] * f[3])

    # Face recognition
    def recognize(self, image, face):

        aligned = self.recognizer.alignCrop(image, face)
        feature = self.recognizer.feature(aligned)

        best_name = "Unknown"
        best_score = -1

        for name, reference in self.features.items():

            score = self.recognizer.match(
                feature,
                reference,
                cv2.FaceRecognizerSF_FR_COSINE
            )

            if score > best_score:
                best_score = score
                best_name = name

        if best_score < self.threshold:
            return "Unknown", best_score

        return best_name, best_score

    # Camera callback
    def callback(self, msg):

        if not self.state == 'FACE ID':
            return

        frame = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )
        
        frame = cv2.flip(frame, 1)

        face = self.detect_face(frame)

        known_detected = False

        if face is not None:

            name, score = self.recognize(frame, face)

            x, y, w, h = map(int, face[:4])

            if name == "Unknown":
                color = (0, 0, 255)       # Red
            else:
                color = (0, 255, 0)       # Green
                known_detected = True

                # Publish only when a new known person is recognized
                if name != self.last_sent_name:
                    letter = name[0].upper()
                    letter_msg = String()
                    letter_msg.data = letter
                    self.letter_pub.publish(letter_msg)

                    self.face_detected_pub.publish(Bool(data=True))

                    self.get_logger().info(
                        f"Recognized: {name} | Published letter: {letter}"
                    )
                    self.last_sent_name = name

            cv2.rectangle(
                frame, (x, y), (x + w, y + h), color, 2
            )

            cv2.putText(
                frame,
                f"{name} ({score:.2f})",
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                color,
                2
            )

        if not known_detected:
            self.last_sent_name = None

        # Publish annotated image
        image_msg = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )
        image_msg.header = msg.header
        self.image_pub.publish(image_msg)


def main(args=None):

    rclpy.init(args=args)

    node = FaceRecognition()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()