#!/usr/bin/env python3
"""Preview the RealSense RGB camera using the Jetson's OpenCV/V4L2 stack."""

import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

import cv2


def find_rgb_device():
    """Select a RealSense capture node advertising the RGB camera's YUYV format."""
    for node in sorted(Path("/sys/class/video4linux").glob("video*")):
        if "realsense" not in (node / "name").read_text().lower():
            continue
        device = "/dev/" + node.name
        formats = subprocess.run(
            ["v4l2-ctl", "-d", device, "--list-formats"],
            capture_output=True, text=True, timeout=5, check=False,
        )
        if "'YUYV'" in formats.stdout:
            return device
    raise RuntimeError("No RealSense RGB device found. Check USB and v4l2-ctl --list-devices.")


def select_display():
    """Allow an SSH launch to use the logged-in Jetson X11 desktop."""
    if not os.environ.get("DISPLAY") and Path("/tmp/.X11-unix/X0").exists():
        os.environ["DISPLAY"] = ":0"
        authority = Path("/run/user") / str(os.getuid()) / "gdm/Xauthority"
        if not os.environ.get("XAUTHORITY") and authority.is_file():
            os.environ["XAUTHORITY"] = str(authority)
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        raise RuntimeError("No desktop display found. Run from the Jetson desktop or use --headless --frames 60.")


def positive_int(value):
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("must be positive")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", help="RGB capture node; auto-detected by default")
    parser.add_argument("--width", type=positive_int, default=640)
    parser.add_argument("--height", type=positive_int, default=480)
    parser.add_argument("--fps", type=positive_int, default=30)
    parser.add_argument("--headless", action="store_true", help="verify capture without a window")
    parser.add_argument("--frames", type=positive_int, help="exit after this many frames")
    parser.add_argument("--snapshot", type=Path, help="save the last captured frame on exit")
    args = parser.parse_args()
    if args.headless and args.frames is None:
        parser.error("--headless requires --frames")
    if not args.headless:
        select_display()

    device = args.device or find_rgb_device()
    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    title = "RealSense RGB Preview - Q or Esc to quit"
    count = 0
    last_frame = None
    window_created = False
    try:
        if not capture.isOpened():
            raise RuntimeError("Cannot open " + device + ". Close other camera applications and check permissions.")
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        capture.set(cv2.CAP_PROP_FPS, args.fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print("Camera: {} | {}x{} at {} fps".format(
            device, int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)), capture.get(cv2.CAP_PROP_FPS)),
            flush=True)
        if not args.headless:
            cv2.namedWindow(title, cv2.WINDOW_NORMAL)
            window_created = True
            print("Preview on DISPLAY={}. Press Q or Esc to close.".format(os.environ.get("DISPLAY", "Wayland")), flush=True)
        start = report = time.monotonic()
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                raise RuntimeError("Camera stopped returning frames. Check the USB connection.")
            last_frame = frame
            count += 1
            if not args.headless:
                cv2.imshow(title, frame)
                if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q"), 27):
                    break
                # Some Jetson GTK builds return -1 for this unsupported property.
                if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) == 0:
                    break
            if args.frames is not None and count >= args.frames:
                break
            now = time.monotonic()
            if now - report >= 5:
                print("Streaming: {} frames, {:.1f} fps".format(count, count / (now - start)), flush=True)
                report = now
        print("Captured {} frames in {:.2f}s".format(count, time.monotonic() - start), flush=True)
    finally:
        capture.release()
        if window_created:
            cv2.destroyAllWindows()
    if args.snapshot and last_frame is not None:
        if not cv2.imwrite(str(args.snapshot), last_frame):
            raise RuntimeError("Could not write snapshot: " + str(args.snapshot))
        print("Snapshot: " + str(args.snapshot), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nPreview stopped.")
    except (RuntimeError, OSError, subprocess.TimeoutExpired, cv2.error) as error:
        print("Error: " + str(error), file=sys.stderr)
        sys.exit(1)
