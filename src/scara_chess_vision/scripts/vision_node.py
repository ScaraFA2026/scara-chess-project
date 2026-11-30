#!/usr/bin/env python3
"""Acquire fresh RealSense frames only when the game asks for them."""

from pathlib import Path
import sys

# Colcon symlink installs the helper modules beside this executable.
sys.path.insert(0, str(Path(__file__).absolute().parent))

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scara_chess_interfaces.msg import Observation, VisionRequest

from camera_preview import find_rgb_device
from vision_processing import BoardNotVisible, PieceClassifier, crop_batch, fen_placement, lock_marker_plane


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
        self.result = self.create_publisher(Observation, "chess/vision/result", 10)
        self.create_subscription(VisionRequest, "chess/vision/request", self.on_request, 10)

    def value(self, parameter):
        return self.get_parameter(parameter).value

    def fresh_frame(self):
        device = self.value("camera_device") or find_rgb_device()
        camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
        try:
            if not camera.isOpened():
                raise RuntimeError("Cannot open RGB camera " + device)
            camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            camera.set(cv2.CAP_PROP_FPS, 30)
            camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            # Opening on request prevents consuming a frame buffered during the user's turn.
            for _ in range(4):
                ok, frame = camera.read()
                if not ok or frame is None:
                    raise RuntimeError("No RGB camera frame")
            return frame
        finally:
            camera.release()

    def on_request(self, request):
        response = Observation()
        response.id = request.id
        try:
            if request.lock:
                self.marker_plane = None
                frame = self.fresh_frame()
                self.marker_plane = lock_marker_plane(frame, self.value("calibration_file"),
                                                     self.value("square_mm"), self.value("marker_mm"))
                self.locked_shape = frame.shape
            else:
                if self.marker_plane is None:
                    raise RuntimeError("Board lock required")
                frame = self.fresh_frame()
                if frame.shape != self.locked_shape:
                    raise RuntimeError("Camera stream dimensions changed; lock the board again")
                batch = crop_batch(frame, self.marker_plane)
                if self.classifier is None:
                    self.classifier = PieceClassifier(self.value("model_manifest"))
                response.placement = fen_placement(self.classifier.classify(batch), self.value("top_left"))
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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
