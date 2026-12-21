
#!/usr/bin/env python3
"""
ROS 2 node: recognize 7 people with YuNet + SFace.

Subscribes:
    /image_raw

Publishes:
    /face_id/image_annotated
    /face_id/names
    /face_id/letter

The letter topic publishes the first letter of a recognized person's name.
"""

import json
import urllib.request
from pathlib import Path

import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory


BASE = "https://github.com/opencv/opencv_zoo/raw/main/models"

MODELS = {
    "yunet.onnx": f"{BASE}/face_detection_yunet/face_detection_yunet_2023mar.onnx",
    "sface.onnx": f"{BASE}/face_recognition_sface/face_recognition_sface_2021dec.onnx",
}

IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}

GREEN, RED = (0, 200, 0), (0, 0, 255)


def ensure_models(model_dir: Path):

    model_dir.mkdir(parents=True, exist_ok=True)

    paths = {}

    for fname, url in MODELS.items():

        p = model_dir / fname

        if not p.exists() or p.stat().st_size < 100_000:

            urllib.request.urlretrieve(url, p)

            if p.stat().st_size < 100_000:
                raise RuntimeError(f"Download of {fname} failed")

        paths[fname] = str(p)

    return paths


class FaceIdNode(Node):

    def __init__(self):

        super().__init__("face_id_node")
        
        pkg_share = Path(get_package_share_directory("arm_vision"))

        self.declare_parameter("refs_dir", str(pkg_share / "references"))
        self.declare_parameter("models_dir", str(pkg_share / "models"))
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("thresh", 0.363)
        self.declare_parameter("expected", 7)
        self.declare_parameter("process_every", 1)
        self.declare_parameter("show", True)

        p = self.get_parameter

        self.thresh = p("thresh").value
        self.every = max(1, p("process_every").value)
        self.show = p("show").value

        self.frame_i = 0

        # Prevent sending the same person's letter repeatedly
        self.last_sent_name = None

        # Load face recognition models
        paths = ensure_models(
            Path(p("models_dir").value).expanduser()
        )

        self.detector = cv2.FaceDetectorYN.create(
            paths["yunet.onnx"],
            "",
            (320, 320),
            score_threshold=0.8,
            nms_threshold=0.3,
            top_k=5000
        )

        self.recognizer = cv2.FaceRecognizerSF.create(
            paths["sface.onnx"], ""
        )

        # Load reference faces
        self.names, self.feats = self.build_gallery(
            Path(p("refs_dir").value).expanduser(),
            p("expected").value
        )

        self.bridge = CvBridge()

        # Publishers
        self.pub_img = self.create_publisher(
            Image,
            "face_id/image_annotated",
            10
        )

        self.pub_names = self.create_publisher(
            String,
            "/face_id/names",
            10
        )
        
        self.face_detected_pub = self.create_publisher(
            Bool,
            "/face_id/face_detected",
            10
        )

        # NEW: First-letter publisher
        self.pub_letter = self.create_publisher(
            String,
            "/face_id/letter",
            10
        )

        # Camera subscriber
        self.create_subscription(
            Image,
            p("image_topic").value,
            self.on_image,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f"Ready. References: {', '.join(self.names)}"
        )

        self.get_logger().info(
            "Letter publisher ready: /face_id/letter"
        )
        
        # State subscriber & variable
        self.state_subscription = self.create_subscription(String, '/task/state', self.task_change_callback, 10)
        self.state = None
        
        
    # --------------------------------------------------
    # Change status
    # --------------------------------------------------
    
    def task_change_callback(self, msg):
        self.state = msg.data   # Get status from task coordinator

    # --------------------------------------------------
    # Face detection
    # --------------------------------------------------

    def detect(self, img):

        h, w = img.shape[:2]

        new_w = ((w + 31) // 32) * 32
        new_h = ((h + 31) // 32) * 32

        padded = cv2.copyMakeBorder(
            img,
            0,
            new_h - h,
            0,
            new_w - w,
            cv2.BORDER_CONSTANT,
            value=(0, 0, 0)
        )

        self.detector.setInputSize((new_w, new_h))

        _, faces = self.detector.detect(padded)

        if faces is None:
            return []

        return [
            face for face in faces
            if face[0] < w and face[1] < h
        ]

    # --------------------------------------------------
    # Face embedding
    # --------------------------------------------------

    def embed(self, img, face):

        return self.recognizer.feature(
            self.recognizer.alignCrop(img, face)
        )

    # --------------------------------------------------
    # Build reference gallery
    # --------------------------------------------------

    def build_gallery(self, ref_dir: Path, expected: int):

        if not ref_dir.is_dir():
            raise RuntimeError(f"refs_dir not found: {ref_dir}")

        names = []
        feats = []

        for f in sorted(
            q for q in ref_dir.iterdir()
            if q.suffix.lower() in IMG_EXT
        ):

            img = cv2.imread(str(f))

            faces = self.detect(img) if img is not None else []

            if not faces:

                self.get_logger().warn(
                    f"No face in {f.name}, skipped"
                )

                continue

            face = max(
                faces,
                key=lambda x: x[2] * x[3]
            )

            names.append(
                f.stem.replace("_", " ")
            )

            feats.append(
                self.embed(img, face)
            )

        if not names:
            raise RuntimeError("No usable reference faces")

        if len(names) != expected:

            self.get_logger().warn(
                f"Expected {expected} references, usable: {len(names)}"
            )

        return names, feats

    # --------------------------------------------------
    # Identify person
    # --------------------------------------------------

    def identify(self, feat):

        scores = [
            self.recognizer.match(
                feat,
                g,
                cv2.FaceRecognizerSF_FR_COSINE
            )
            for g in self.feats
        ]

        i = int(np.argmax(scores))

        return (
            (self.names[i], scores[i])
            if scores[i] >= self.thresh
            else ("Unknown", scores[i])
        )

    # --------------------------------------------------
    # Publish first letter
    # --------------------------------------------------

    def publish_letter(self, name):

        if name == "Unknown":
            return

        # Send only when a new person is recognized
        if name == self.last_sent_name:
            return

        letter = name[0].upper()

        msg = String()
        msg.data = letter

        self.pub_letter.publish(msg)

        self.get_logger().info(
            f"Recognized: {name} | Published letter: {letter}"
        )
        
        face_detected = Bool()
        self.face_detected_pub.publish(Bool(data=True))

        self.last_sent_name = name

    # --------------------------------------------------
    # Camera callback
    # --------------------------------------------------

    def on_image(self, msg: Image):
        # Work only if current state is FACE ID
        if not self.state == 'FACE ID':
            return
        
        self.frame_i += 1

        if self.frame_i % self.every:
            return

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            "bgr8"
        )

        out = frame.copy()

        results = []

        for face in self.detect(frame):

            name, score = self.identify(
                self.embed(frame, face)
            )

            known = name != "Unknown"

            # NEW: Publish recognized person's first letter
            if known:
                self.publish_letter(name)

            color = GREEN if known else RED

            x, y, w, h = face[:4].astype(int)

            cv2.rectangle(
                out,
                (x, y),
                (x + w, y + h),
                color,
                2
            )

            label = f"{name} {score:.2f}"

            (tw, th), bl = cv2.getTextSize(
                label,
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                2
            )

            ty = max(y, th + bl + 4)

            cv2.rectangle(
                out,
                (x, ty - th - bl - 4),
                (x + tw + 6, ty),
                color,
                -1
            )

            cv2.putText(
                out,
                label,
                (x + 3, ty - bl - 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 255),
                2,
                cv2.LINE_AA
            )

            results.append({
                "name": name,
                "known": known,
                "score": round(float(score), 3),
                "box": [
                    int(x),
                    int(y),
                    int(w),
                    int(h)
                ]
            })

        # Reset when no known person is detected
        if not any(r["known"] for r in results):
            self.last_sent_name = None

        # Publish annotated image
        out_msg = self.bridge.cv2_to_imgmsg(
            out,
            "bgr8"
        )

        out_msg.header = msg.header

        self.pub_img.publish(out_msg)

        # Publish recognition results
        self.pub_names.publish(
            String(
                data=json.dumps({
                    "stamp": {
                        "sec": msg.header.stamp.sec,
                        "nanosec": msg.header.stamp.nanosec
                    },
                    "faces": results
                })
            )
        )

        if self.show:

            cv2.imshow(
                "face_id (q to close window)",
                out
            )

            cv2.waitKey(1)

# --------------------------------------------------
# Main
# --------------------------------------------------

def main(args=None):

    rclpy.init(args=args)

    node = FaceIdNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        cv2.destroyAllWindows()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
