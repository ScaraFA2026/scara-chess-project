"""Height-aware projection for flat marker tops parallel to the chessboard."""

import json
from pathlib import Path

import cv2
import numpy as np


def load_calibration(path, width, height):
    data = json.loads(Path(path).read_text())
    if data["width"] != width or data["height"] != height:
        raise RuntimeError("Camera calibration resolution does not match the selected stream.")
    matrix = np.asarray(data["camera_matrix"], dtype=np.float64)
    coefficients = np.asarray(data["distortion_coefficients"], dtype=np.float64)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise RuntimeError("Invalid camera intrinsics.")
    # This camera reports Inverse Brown Conrady with zero coefficients. Do not
    # silently treat a future nonzero inverse model as OpenCV's forward model.
    if not np.allclose(coefficients, 0):
        raise RuntimeError("Nonzero distortion needs model-specific undistortion before height correction.")
    return matrix, data


def plane_at_height(board, camera_matrix, square_size_mm, piece_height_mm):
    """Map board XY to pixels at a measured height toward the camera.

    Board XY is measured in square units. Pose is solved in mm from the 49
    board corners. The elevated plane changes only the pose translation term.
    """
    if not np.isfinite(square_size_mm) or square_size_mm <= 0:
        raise RuntimeError("Square size must be positive and finite.")
    if not np.isfinite(piece_height_mm) or piece_height_mm < 0:
        raise RuntimeError("Piece height must be nonnegative and finite.")
    ideal = np.array([(col, row, 0) for row in range(1, 8)
                      for col in range(1, 8)], dtype=np.float64)
    object_points = ideal * square_size_mm
    image_points = np.ascontiguousarray(board["corners"], dtype=np.float64).reshape(-1, 2)
    ok, rotation_vector, translation = cv2.solvePnP(
        object_points, image_points, camera_matrix, None,
        flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("Could not estimate the board pose for height correction.")
    rotation, _ = cv2.Rodrigues(rotation_vector)
    translation = translation.reshape(3)
    camera_center = -rotation.T @ translation
    camera_height = abs(float(camera_center[2]))
    if camera_height <= piece_height_mm:
        raise RuntimeError("Piece height must be below the estimated camera-to-board distance.")
    projected, _ = cv2.projectPoints(
        object_points, rotation_vector, translation, camera_matrix, None)
    pose_rmse = float(np.sqrt(np.mean(np.sum(
        (projected.reshape(-1, 2) - image_points) ** 2, axis=1))))
    if pose_rmse > 3.0:
        raise RuntimeError("Camera/board pose mismatch: {:.2f}px. Check calibration and board geometry.".format(pose_rmse))
    height_z = np.copysign(piece_height_mm, camera_center[2])
    elevated_translation = translation + rotation[:, 2] * height_z
    units = np.diag([square_size_mm, square_size_mm, 1.0])
    board_pose_h = camera_matrix @ np.column_stack(
        (rotation[:, 0], rotation[:, 1], translation)) @ units
    marker_pose_h = camera_matrix @ np.column_stack(
        (rotation[:, 0], rotation[:, 1], elevated_translation)) @ units
    # Anchor zero height exactly to the measured board homography; retain the
    # relative height-plane transform from the calibrated camera pose.
    marker_h = board["homography"] @ np.linalg.inv(board_pose_h) @ marker_pose_h
    marker_h /= marker_h[2, 2]
    centers = np.array([(col + 0.5, row + 0.5)
                        for row in range(8) for col in range(8)], dtype=np.float32).reshape(-1, 1, 2)
    board_pixels = cv2.perspectiveTransform(centers, board["homography"])
    marker_pixels = cv2.perspectiveTransform(centers, marker_h)
    shifts = np.linalg.norm((marker_pixels - board_pixels).reshape(-1, 2), axis=1)
    return {"homography": marker_h, "corners": board["corners"], "rmse": board["rmse"],
            "height_mm": float(piece_height_mm), "square_size_mm": float(square_size_mm),
            "camera_height_mm": camera_height, "pose_rmse_px": pose_rmse,
            "max_center_shift_px": float(shifts.max()),
            "board_surface_homography": board["homography"]}
