"""Virtual D435 for the full-game test. Only frame acquisition is replaced.

A pinhole camera faces an 8×8 checkerboard 540 mm away, with H1 at the image's
top left. Flat markers at 63 mm encode piece type in the magnitude of their
grayscale offset from 128, and side in its sign. The fixture ONNX reads each
crop's central third, tests that sign and assigns the closest magnitude.
"""
import json
from pathlib import Path
import runpy

from ament_index_python.packages import get_package_prefix
import numpy as np
from rclpy.parameter import Parameter


def create_camera(pieces):
    lib = Path(get_package_prefix("scara_chess_vision")) / "lib/scara_chess_vision"
    production_node = runpy.run_path(str(lib / "vision_node"))["VisionNode"]
    intrinsics = json.loads((lib / "realsense_color_calibration.json").read_text())
    k = intrinsics["camera_matrix"]

    def edges(center_px, focal_px, distance_mm):
        return np.rint(center_px + (np.arange(9) - 4) * 31.75 * focal_px / distance_mm).astype(int)

    def render(empty_board):
        distance = 540.0 if empty_board else 540.0 - 63.0
        xs = edges(k[0][2], k[0][0], distance)
        ys = edges(k[1][2], k[1][1], distance)
        frame = np.full((480, 640, 3), 127, dtype=np.uint8)
        occupants = {} if empty_board else pieces()
        for row, rank in enumerate("12345678"):
            for col, file in enumerate("hgfedcba"):
                if empty_board:
                    gray = 232 if (row + col) % 2 else 24
                else:
                    marker = occupants.get(file + rank, ".")
                    magnitude = 18 * ".pnbrqk".index(marker.lower())
                    gray = 128 + (magnitude if marker.isupper() else -magnitude)
                frame[ys[row]:ys[row+1], xs[col]:xs[col+1]] = gray
        return frame

    class SyntheticCamera(production_node):
        def fresh_frame(self):
            # on_request clears its lock before requesting the calibration image.
            return render(self.marker_plane is None)

    camera = SyntheticCamera()
    manifest = Path(__file__).with_name("fixtures") / "marker_model.json"
    camera.set_parameters([Parameter("model_manifest", value=str(manifest.resolve()))])
    return camera
