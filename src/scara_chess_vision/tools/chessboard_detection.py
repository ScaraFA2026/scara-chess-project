#!/usr/bin/env python3
"""Detect a chessboard's 7x7 inner corners and project its 64 square boundaries."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from camera_preview import find_rgb_device, positive_int, select_display
from piece_height import load_calibration, plane_at_height


def square_name(row, col, top_left):
    # Board orientation is supplied by the user, not inferred from the pattern.
    if top_left == "a8":
        file_index, rank = col, 8 - row
    elif top_left == "h1":
        file_index, rank = 7 - col, row + 1
    elif top_left == "a1":
        file_index, rank = row, col + 1
    else:  # h8
        file_index, rank = 7 - row, 8 - col
    return chr(ord("a") + file_index) + str(rank)


def project(homography, points):
    points = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(points, homography).reshape(-1, 2)


def detect_board(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    corners = None
    # Upsampling and a small background crop help with the occupied physical board.
    for margin, scale in ((0.05, 1.5), (0.0, 1.0), (0.1, 1.5)):
        x, y = int(width * margin), int(height * margin * 0.5)
        search = gray[y:height-y, x:width-x]
        if scale != 1.0:
            search = cv2.resize(search, None, fx=scale, fy=scale)
        found, candidate = cv2.findChessboardCornersSB(
            search, (7, 7),
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
        if found:
            corners = candidate / scale + np.float32([x, y])
            break
    if corners is None:
        return None
    grid = corners.reshape(7, 7, 2)
    # Choose image-relative top-left ordering, including 90-degree rotations.
    variants = []
    for base in (grid, grid.transpose(1, 0, 2)):
        variants.extend((base, base[::-1], base[:, ::-1], base[::-1, ::-1]))
    def alignment(candidate):
        right = candidate[0, -1] - candidate[0, 0]
        down = candidate[-1, 0] - candidate[0, 0]
        return right[0] / np.linalg.norm(right) + down[1] / np.linalg.norm(down)
    corners = max(variants, key=alignment).reshape(-1, 2).copy()
    ideal = np.array([(col, row) for row in range(1, 8)
                      for col in range(1, 8)], dtype=np.float32)
    homography, _ = cv2.findHomography(ideal, corners, method=0)
    if homography is None or not np.isfinite(homography).all():
        return None
    errors = np.linalg.norm(project(homography, ideal) - corners, axis=1)
    rmse = float(np.sqrt(np.mean(errors ** 2)))
    outer = project(homography, [(0, 0), (8, 0), (8, 8), (0, 8)])
    height, width = frame.shape[:2]
    if (rmse > 2.5 or errors.max() > 6 or not np.isfinite(outer).all()
            or not cv2.isContourConvex(outer.astype(np.float32))
            or cv2.contourArea(outer.astype(np.float32)) < width * height * 0.02
            or (outer[:, 0] < 0).any() or (outer[:, 0] >= width).any()
            or (outer[:, 1] < 0).any() or (outer[:, 1] >= height).any()):
        return None
    return {"homography": homography, "corners": corners, "rmse": rmse}


def square_records(board, top_left):
    result = []
    for row in range(8):
        for col in range(8):
            polygon = project(board["homography"], [
                (col, row), (col + 1, row), (col + 1, row + 1), (col, row + 1)])
            center = project(board["homography"], [(col + 0.5, row + 0.5)])[0]
            result.append({"square": square_name(row, col, top_left),
                           "polygon_px": polygon.tolist(), "center_px": center.tolist()})
    return result


def text(image, message, point, scale=0.45, color=(0, 255, 0)):
    cv2.putText(image, message, point, cv2.FONT_HERSHEY_SIMPLEX, scale,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(image, message, point, cv2.FONT_HERSHEY_SIMPLEX, scale,
                color, 1, cv2.LINE_AA)


def overlay(frame, board, top_left, locked=False):
    view = frame.copy()
    if board is None:
        text(view, "SEARCHING: show all 7x7 inner corners", (8, 20), color=(0, 180, 255))
    else:
        color = (0, 200, 255) if locked else (0, 255, 0)
        for step in range(9):
            for endpoints in ([(step, 0), (step, 8)], [(0, step), (8, step)]):
                points = np.rint(project(board["homography"], endpoints)).astype(np.int32)
                cv2.line(view, tuple(points[0]), tuple(points[1]), color, 1, cv2.LINE_AA)
        for square in square_records(board, top_left):
            x, y = np.rint(square["center_px"]).astype(int)
            text(view, square["square"], (x - 8, y + 4), scale=0.33, color=color)
        state = "LOCKED (fixed board/camera)" if locked else "DETECTED: 49 corners / 64 squares"
        text(view, "{} | error {:.2f}px".format(state, board["rmse"]), (8, 20), color=color)
    text(view, "Q quit | L lock/unlock | R reset | S save", (8, frame.shape[0] - 10), scale=0.4)
    return view


def rectified_view(frame, board, top_left, locked=False, size=640):
    """Rectify the board plane; raised piece tops retain height parallax."""
    margin = 40
    view = np.zeros((size, size, 3), dtype=np.uint8)
    if board is None:
        text(view, "SEARCHING FOR BOARD", (20, size // 2), color=(0, 180, 255))
        return view
    scale = (size - 2 * margin) / 8.0
    board_to_rectified = np.array([[scale, 0, margin], [0, scale, margin], [0, 0, 1]], dtype=float)
    image_to_rectified = board_to_rectified @ np.linalg.inv(board["homography"])
    view = cv2.warpPerspective(frame, image_to_rectified, (size, size))
    color = (0, 200, 255) if locked else (0, 255, 0)
    for step in range(9):
        position = int(round(margin + step * scale))
        cv2.line(view, (position, margin), (position, size-margin), color, 1, cv2.LINE_AA)
        cv2.line(view, (margin, position), (size-margin, position), color, 1, cv2.LINE_AA)
    for row in range(8):
        for col in range(8):
            point = (int(margin + col * scale + 4), int(margin + row * scale + 14))
            text(view, square_name(row, col, top_left), point, scale=0.36, color=color)
    if "height_mm" in board:
        text(view, "COMMON PIECE TOP PLANE: {:.0f}mm".format(board["height_mm"]), (8, 20), scale=0.4, color=(255, 160, 255))
        text(view, "Click marker TOP to inspect its corrected square", (8, size-12), scale=0.38)
    else:
        text(view, "BOARD PLANE - raised piece tops still have parallax", (8, 20), scale=0.38)
        text(view, "Click the piece BASE to inspect its board square", (8, size-12), scale=0.38)
    return view


def clicked_square(point, board, top_left):
    if board is None:
        return "No board detected"
    col, row = project(np.linalg.inv(board["homography"]), [point])[0]
    if not (0 <= col < 8 and 0 <= row < 8):
        return "Outside board (x={:.2f}, y={:.2f})".format(col, row)
    return "{} (x={:.2f}, y={:.2f})".format(
        square_name(int(row), int(col), top_left), col, row)


def save_result(frame, board, args, locked=False, height_board=None):
    view = overlay(frame, board, args.top_left, locked)
    if not cv2.imwrite(str(args.snapshot), view):
        raise RuntimeError("Cannot write " + str(args.snapshot))
    if args.rectified:
        rectified_path = args.snapshot.with_name(args.snapshot.stem + "-rectified" + args.snapshot.suffix)
        if not cv2.imwrite(str(rectified_path), rectified_view(frame, height_board if height_board is not None else board, args.top_left, locked)):
            raise RuntimeError("Cannot write " + str(rectified_path))
        print("Rectified board: " + str(rectified_path), flush=True)
    raw_path = args.snapshot.with_name(args.snapshot.stem + "-raw" + args.snapshot.suffix)
    if not cv2.imwrite(str(raw_path), frame):
        raise RuntimeError("Cannot write " + str(raw_path))
    payload = {"detected": board is not None, "locked": locked,
               "image_size": {"width": frame.shape[1], "height": frame.shape[0]},
               "top_left": args.top_left, "units": "pixels",
               "orientation_source": "user supplied --top-left",
               "plane": "board surface; raised piece tops require height correction",
               "squares": []}
    if board is not None:
        payload.update({"inner_corners": board["corners"].tolist(),
                        "homography_board_to_image": board["homography"].tolist(),
                        "fit_rmse_px": board["rmse"],
                        "squares": square_records(board, args.top_left)})
    if height_board is not None:
        payload["marker_plane"] = {
            "height_mm": height_board["height_mm"],
            "square_size_mm": height_board["square_size_mm"],
            "camera_height_mm": height_board["camera_height_mm"],
            "pose_rmse_px": height_board["pose_rmse_px"],
            "max_center_shift_px": height_board["max_center_shift_px"],
            "homography_marker_xy_to_image": height_board["homography"].tolist(),
            "squares": square_records(height_board, args.top_left),
            "applies_to": "marker tops at the selected height only"}
    args.export.write_text(json.dumps(payload, indent=2) + "\n")
    print("Saved {} and {}".format(args.snapshot, args.export), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="RGB video node; auto-detected by default")
    parser.add_argument("--width", type=positive_int, default=640)
    parser.add_argument("--height", type=positive_int, default=480)
    parser.add_argument("--fps", type=positive_int, default=30)
    parser.add_argument("--top-left", choices=("a8", "h1", "a1", "h8"), default="a8",
                        help="physical square at image top-left (default: a8)")
    parser.add_argument("--rectified", action="store_true", help="also show a board-plane rectified view")
    parser.add_argument("--piece-height-mm", type=float, default=63.0, help="fixed common marker plane above board (default: 63 mm)")
    parser.add_argument("--square-size-mm", type=float, default=31.75, help="physical square width (default: 31.75 mm)")
    parser.add_argument("--adjust-height", action="store_true", help="enable the optional diagnostic height slider")
    parser.add_argument("--calibration", type=Path, default=Path(__file__).with_name("realsense_color_calibration.json"))
    parser.add_argument("--save-first-detection", action="store_true", help="save a verification snapshot on the first valid live detection")
    parser.add_argument("--image", type=Path, help="test a still image instead of opening the camera")
    parser.add_argument("--snapshot", type=Path, default=Path("/tmp/scara-board-overlay.jpg"))
    parser.add_argument("--export", type=Path, default=Path("/tmp/scara-board-squares.json"))
    args = parser.parse_args()
    if args.piece_height_mm is not None:
        if not math.isfinite(args.piece_height_mm) or not 0 <= args.piece_height_mm <= 150:
            parser.error("--piece-height-mm must be between 0 and 150")
        if args.square_size_mm is None or not math.isfinite(args.square_size_mm) or args.square_size_mm <= 0:
            parser.error("height correction requires a positive --square-size-mm")
        args.rectified = True
        camera_matrix, calibration = load_calibration(args.calibration, args.width, args.height)
    else:
        camera_matrix = None
    def height_plane(board):
        return plane_at_height(board, camera_matrix, args.square_size_mm, args.piece_height_mm) if board is not None and camera_matrix is not None else None
    cv2.setNumThreads(2)
    if args.image:
        frame = cv2.imread(str(args.image))
        if frame is None:
            raise RuntimeError("Cannot read " + str(args.image))
        board = detect_board(frame)
        height_board = height_plane(board)
        save_result(frame, board, args, height_board=height_board)
        if height_board is not None:
            print("Marker height {:.1f}mm; camera height {:.1f}mm; maximum shift {:.1f}px".format(
                height_board["height_mm"], height_board["camera_height_mm"], height_board["max_center_shift_px"]), flush=True)
        print("DETECTED 49 corners / 64 squares, RMSE {:.3f}px".format(board["rmse"])
              if board else "Board not detected", flush=True)
        return 0 if board is not None else 2

    select_display()
    capture = cv2.VideoCapture(args.device or find_rgb_device(), cv2.CAP_V4L2)
    title = "RealSense Chessboard Detection"
    if not capture.isOpened():
        capture.release()
        raise RuntimeError("Cannot open camera. Close other camera applications.")
    executor = ThreadPoolExecutor(max_workers=1)
    future = None
    board = None
    height_board = None
    locked = False
    detected_at = 0.0
    next_detection = 0.0
    report = 0.0
    count = 0
    selection = None
    def inspect_click(event, x, y, flags, panel):
        nonlocal selection
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if panel == "rectified":
            # Convert the displayed rectified coordinate back to camera pixels.
            if board is None:
                selection = "No board detected"
                return
            active_plane = height_board if height_board is not None else board
            point = project(active_plane["homography"], [((x-40)/70.0, (y-40)/70.0)])[0]
        else:
            point = (x, y)
        base_square = clicked_square(point, board, args.top_left)
        if height_board is not None:
            top_square = clicked_square(point, height_board, args.top_left)
            selection = "Base: {} | {:.0f}mm top: {}".format(
                base_square.split(" (")[0], height_board["height_mm"], top_square.split(" (")[0])
            print("Clicked board plane: {}; marker plane: {}".format(base_square, top_square), flush=True)
        else:
            selection = base_square
        print("Clicked: " + selection, flush=True)
    try:
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        capture.set(cv2.CAP_PROP_FPS, args.fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, args.width, args.height)
        cv2.setMouseCallback(title, inspect_click, "camera")
        if args.rectified:
            cv2.moveWindow(title, 20, 40)
            cv2.namedWindow("RealSense Rectified Board", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("RealSense Rectified Board", 640, 640)
            cv2.moveWindow("RealSense Rectified Board", args.width + 50, 40)
            cv2.setMouseCallback("RealSense Rectified Board", inspect_click, "rectified")
            if camera_matrix is not None and args.adjust_height:
                cv2.createTrackbar("Marker height mm", "RealSense Rectified Board", int(round(args.piece_height_mm)), 150, lambda value: None)
            if camera_matrix is not None:
                print("Height correction ACTIVE at {:.0f}mm; square {:.2f}mm; {}".format(args.piece_height_mm, args.square_size_mm, "adjustable" if args.adjust_height else "FIXED common plane"), flush=True)
        print("Started live board detection; image top-left = " + args.top_left, flush=True)
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                raise RuntimeError("Camera stopped returning frames.")
            count += 1
            now = time.monotonic()
            if future is not None and future.done():
                result = future.result()
                future = None
                if not locked:
                    board = result
                    height_board = height_plane(board)
                    detected_at = now if result is not None else 0.0
            if not locked and now - detected_at > 1.0:
                board = None
                height_board = None
            if camera_matrix is not None and args.adjust_height:
                slider_height = cv2.getTrackbarPos("Marker height mm", "RealSense Rectified Board")
                if slider_height != args.piece_height_mm:
                    args.piece_height_mm = float(slider_height)
                    height_board = height_plane(board)
                    selection = None
                    print("Marker height changed to {}mm".format(slider_height), flush=True)
            if not locked and future is None and now >= next_detection:
                future = executor.submit(detect_board, frame.copy())
                next_detection = now + 0.25
            if args.save_first_detection and board is not None:
                save_result(frame, board, args, locked, height_board)
                args.save_first_detection = False
            camera_view = overlay(frame, board, args.top_left, locked)
            if height_board is not None:
                # Magenta outlines show where tops at this height project; green/orange
                # remains the actual board-surface grid.
                for step in range(9):
                    for endpoints in ([(step, 0), (step, 8)], [(0, step), (8, step)]):
                        points = np.rint(project(height_board["homography"], endpoints)).astype(np.int32)
                        cv2.line(camera_view, tuple(points[0]), tuple(points[1]), (255, 80, 255), 1, cv2.LINE_AA)
                text(camera_view, "Magenta: {:.0f}mm tops | max shift {:.1f}px".format(
                    height_board["height_mm"], height_board["max_center_shift_px"]), (8, 62), scale=0.4, color=(255, 160, 255))
            if selection:
                text(camera_view, "Clicked: " + selection, (8, 42), scale=0.4)
            cv2.imshow(title, camera_view)
            if args.rectified:
                cv2.imshow("RealSense Rectified Board", rectified_view(
                    frame, height_board if height_board is not None else board, args.top_left, locked))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            if key in (ord("l"), ord("L")) and board is not None:
                locked = not locked
                print("Grid " + ("LOCKED; keep board/camera fixed" if locked else "unlocked"), flush=True)
            if key in (ord("r"), ord("R")):
                locked, board, height_board = False, None, None
                # Discard a pre-reset result without queuing extra work.
                if future is not None:
                    future.result()
                    future = None
                next_detection = 0.0
            if key in (ord("s"), ord("S")):
                save_result(frame, board, args, locked, height_board)
            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) == 0:
                break
            if args.rectified and cv2.getWindowProperty("RealSense Rectified Board", cv2.WND_PROP_VISIBLE) == 0:
                break
            if now - report >= 5:
                status = ("LOCKED" if locked else "DETECTED") if board is not None else "SEARCHING"
                detail = " | 49 corners, 64 squares, RMSE {:.2f}px".format(board["rmse"]) if board is not None else ""
                if height_board is not None:
                    detail += " | top {:.0f}mm, camera {:.1f}mm, shift {:.1f}px".format(
                        height_board["height_mm"], height_board["camera_height_mm"], height_board["max_center_shift_px"])
                print("{} | frame {}{}".format(status, count, detail), flush=True)
                report = now
    finally:
        capture.release()
        cv2.destroyAllWindows()
        executor.shutdown(wait=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nBoard detection stopped.")
    except (RuntimeError, OSError, cv2.error) as error:
        print("Error: " + str(error), file=sys.stderr)
        sys.exit(1)
