#!/usr/bin/env python3

import json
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

        # 4-second lock-in settings
        self.lock_hold_sec = 4.0
        self.candidate_name = None
        self.candidate_start_time = None
        self.lock_progress = 0.0
        self.last_sent_name = None

        # Prevent repeated publishing
        self.last_published_result = None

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
            Image, '/face_id/debug_image', 10
        )

        self.overlay_pub = self.create_publisher(
            String, '/face_id/overlay', 10
        )

        # State subscriber
        self.state_subscription = self.create_subscription(
            String, '/task/state', self.task_change_callback, 10
        )

        self.state = None

        self.get_logger().info("Face recognition is running!")

    def task_change_callback(self, msg):
        new_state = msg.data

        if new_state == 'FACE ID' and self.state != 'FACE ID':
            self.reset_lock_timer()
            self.last_sent_name = None
            self.last_published_result = None

        self.state = new_state

    def reset_lock_timer(self):
        self.candidate_name = None
        self.candidate_start_time = None
        self.lock_progress = 0.0

    # Face detection
    def detect_face(self, image):
        h, w = image.shape[:2]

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
        best_score = -1.0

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
            return "Unknown", float(best_score)

        return best_name, float(best_score)

    # Camera callback
    def callback(self, msg):

        # Run during HAND CONTROL and FACE ID
        if self.state not in ('FACE ID', 'HAND CONTROL'):
            return

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        frame = cv2.flip(frame, 1)

        face = self.detect_face(frame)

        known_detected = False
        overlay_payload = None

        now = self.get_clock().now().nanoseconds * 1e-9

        if face is not None:

            name, score = self.recognize(frame, face)

            x, y, w, h = map(int, face[:4])

            overlay_payload = {
                'x': x,
                'y': y,
                'w': w,
                'h': h,
                'name': name,
                'score': round(score, 2),
                'known': name != "Unknown",
            }

            # UNKNOWN PERSON
            if name == "Unknown":

                color = (0, 0, 255)

                self.reset_lock_timer()

                # Publish Unknown immediately during FACE ID
                if (
                    self.state == 'FACE ID'
                    and self.last_published_result != "Unknown"
                ):

                    self.letter_pub.publish(
                        String(data="Unknown")
                    )

                    self.face_detected_pub.publish(
                        Bool(data=False)
                    )

                    self.get_logger().info(
                        "Unknown person detected | Published: Unknown"
                    )

                    self.last_published_result = "Unknown"

            # RECOGNIZED PERSON
            else:

                color = (0, 255, 0)
                known_detected = True

                # 4-second lock-in during FACE ID
                if (
                    self.state == 'FACE ID'
                    and name != self.last_sent_name
                ):

                    if self.candidate_name != name:

                        self.candidate_name = name
                        self.candidate_start_time = now
                        self.lock_progress = 0.0

                    else:

                        elapsed = now - self.candidate_start_time

                        self.lock_progress = min(
                            elapsed / self.lock_hold_sec,
                            1.0
                        )

                        if self.lock_progress >= 1.0:

                            letter = name[0].upper()

                            if self.last_published_result != letter:

                                self.letter_pub.publish(
                                    String(data=letter)
                                )

                                self.face_detected_pub.publish(
                                    Bool(data=True)
                                )

                                self.get_logger().info(
                                    f"Locked in: {name} | "
                                    f"Published letter: {letter}"
                                )

                                self.last_published_result = letter

                            self.last_sent_name = name
                            self.reset_lock_timer()

            # Draw bounding box
            cv2.rectangle(
                frame,
                (x, y),
                (x + w, y + h),
                color,
                2
            )

            # Display name and similarity score
            label = f"{name} ({score:.2f})"

            if (
                self.state == 'FACE ID'
                and self.lock_progress > 0.0
                and name == self.candidate_name
            ):
                label += f" [{self.lock_progress * 100:.0f}%]"

            cv2.putText(
                frame,
                label,
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                color,
                2
            )

            # Draw 4-second progress bar
            if (
                self.state == 'FACE ID'
                and self.lock_progress > 0.0
                and name == self.candidate_name
            ):

                bar_w = int(w * self.lock_progress)

                cv2.rectangle(
                    frame,
                    (x, y + h + 4),
                    (x + w, y + h + 12),
                    (40, 40, 40),
                    -1
                )

                cv2.rectangle(
                    frame,
                    (x, y + h + 4),
                    (x + bar_w, y + h + 12),
                    (0, 255, 0),
                    -1
                )

        else:
            self.reset_lock_timer()

        # Reset after the face disappears or is unknown
        if not known_detected and self.state == 'FACE ID':
            self.last_sent_name = None

        # Reset publishing lock when no face is present
        if face is None and self.state == 'FACE ID':
            self.last_published_result = None

        # Share overlay data with HandController
        self.overlay_pub.publish(
            String(
                data=json.dumps(overlay_payload)
                if overlay_payload else ""
            )
        )

        # Publish annotated image during FACE ID
        if self.state == 'FACE ID':

            image_msg = self.bridge.cv2_to_imgmsg(
                frame,
                encoding='bgr8'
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