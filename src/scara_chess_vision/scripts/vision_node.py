#!/usr/bin/env python3
"""Classify fresh frames from a continuously streaming RealSense RGB camera."""

import os
from pathlib import Path
import sys
import time

# Colcon symlink installs the helper modules beside this executable.
sys.path.insert(0, str(Path(__file__).absolute().parent))

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scara_chess_interfaces.msg import Observation, ReviewRequest, VisionRequest

from sensor_msgs.msg import Image
from inference_preview import InferencePreview
from camera_preview import ContinuousRGB
from training_review import ReviewQueue
from vision_processing import BoardNotVisible, PieceClassifier, crop_batch, fen_placement, lock_marker_plane, local_log_contrast, highlight_log_contrast


class VisionNode(Node):
    def __init__(self):
        super().__init__("vision_node")
        self.declare_parameter("camera_device", "")
        self.declare_parameter("top_left", "h1")
        self.declare_parameter("square_mm", 31.75)
        self.declare_parameter("marker_mm", 63.0)
        self.declare_parameter("model_manifest", "")
        self.declare_parameter("calibration_file", str(
            Path(__file__).with_name("realsense_color_calibration.json")))
        self.marker_plane = None
        self.locked_shape = None
        self.classifier = None
        self.glare_preprocess = self.declare_parameter(
            "glare_preprocessing", os.getenv("SCARA_GLARE_PREPROCESS", "current")).value
        if self.glare_preprocess not in ("current", "local_log_contrast", "highlight_log_contrast"):
            raise ValueError("Unknown glare preprocessing: " + self.glare_preprocess)
        self.result = self.create_publisher(Observation, "chess/vision/result", 10)
        self.create_subscription(VisionRequest, "chess/vision/request", self.on_request, 10)
        self.review = ReviewQueue(self.declare_parameter("review_directory", str(
            Path.home() / ".local/share/scara-chess/training-review")).value)
        self.create_subscription(ReviewRequest, "chess/vision/review", self.on_review, 10)

        port = self.declare_parameter("preview_port", 0).value
        self.preview = InferencePreview(port) if port else None
        if self.preview:
            self.image_pub = self.create_publisher(Image, "chess/vision/annotated", 1)
            self.create_timer(1.0, self.preview_frame)
        self.camera = ContinuousRGB(self.value("camera_device"))

    def show(self, frame, message, **prediction):
        image = self.preview.update(frame, message, **prediction)
        if image is not None and self.image_pub.get_subscription_count():
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "d435_color_optical_frame"
            msg.height, msg.width = image.shape[:2]
            msg.encoding = "bgr8"
            msg.step = msg.width * 3
            msg.data = image.tobytes()
            self.image_pub.publish(msg)

    def classify_frame(self, frame):
        if frame.shape != self.locked_shape:
            raise RuntimeError("Camera stream dimensions changed; lock the board again")
        if self.classifier is None:
            self.classifier = PieceClassifier(self.value("model_manifest"))
        batch = crop_batch(frame, self.marker_plane)
        if self.glare_preprocess == "local_log_contrast":
            batch = local_log_contrast(batch)
        elif self.glare_preprocess == "highlight_log_contrast":
            batch = highlight_log_contrast(batch)
        labels = self.classifier.classify(batch)
        orientation = self.value("top_left")
        fen = fen_placement(labels, orientation)
        if self.preview:
            self.show(frame, "Model prediction", plane=self.marker_plane,
                      labels=labels, orientation=orientation, fen=fen)
        return fen

    def preview_frame(self):
        # Same executor and camera owner as game captures. Only game requests publish observations.
        frame = None
        try:
            frame = self.camera.fresh_frame()
            if self.marker_plane is None:
                self.show(frame, "Waiting for empty-board lock")
            else:
                self.classify_frame(frame)
        except Exception as error:
            self.show(frame, str(error))

    def value(self, parameter):
        return self.get_parameter(parameter).value

    def on_review(self, request):
        try:
            path = self.review.save(request)
            self.get_logger().info(f"Saved {request.reason} for review: {path.name}")
        except Exception as error:
            self.get_logger().error(f"Could not archive observation {request.id}: {error}")

    def on_request(self, request):
        response = Observation()
        response.id = request.id
        try:
            if request.lock:
                self.marker_plane = None
                frame = self.camera.fresh_frame()
                self.marker_plane = lock_marker_plane(frame, self.value("calibration_file"),
                                                     self.value("square_mm"), self.value("marker_mm"))
                self.locked_shape = frame.shape
            else:
                if self.marker_plane is None:
                    raise RuntimeError("Board lock required")
                frame = self.camera.fresh_frame()
                captured_at = time.time()
                response.placement = self.classify_frame(frame)
                self.review.remember(request.id, frame, self.marker_plane, self.value("top_left"),
                                     response.placement, self.classifier.checkpoint_sha256, captured_at, self.glare_preprocess)
        except BoardNotVisible as error:
            response.retryable_lock = True
            response.error = str(error)
        except Exception as error:
            # Every request must return its own id, including camera/ONNX backend errors.
            response.error = str(error)
            self.get_logger().error(response.error)
        self.result.publish(response)


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.camera.close()
        if node.preview:
            node.preview.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
