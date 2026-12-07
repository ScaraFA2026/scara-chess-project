#!/usr/bin/env python3
"""Preview the RealSense RGB camera using the Jetson's OpenCV/V4L2 stack."""

from contextlib import ExitStack
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from threading import Condition, Event, Thread
import time

import cv2

from rgb_profile import RGBControls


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


def verify_rgb_stream(camera, frame):
    fourcc = int(camera.get(cv2.CAP_PROP_FOURCC))
    fmt = fourcc.to_bytes(4, "little").decode("ascii", errors="replace")
    fps = camera.get(cv2.CAP_PROP_FPS)
    if frame is None or frame.shape != (480, 640, 3) or fmt != "YUYV" or not 29.5 <= fps <= 30.5:
        raise RuntimeError(f"Expected 640x480 YUYV at 30 fps; got {fmt}, {fps} fps, shape {getattr(frame,'shape',None)}")


class ContinuousRGB:
    """Keep exposure running and supply fresh frames to button and preview requests."""

    def __init__(self, device):
        self.device = device
        self.stop = Event()
        self.changed = Condition()
        self.frame = None
        self.started_read = 0.0
        self.error = ""
        self.thread = Thread(target=self._capture, name="d435-rgb", daemon=True)
        self.thread.start()

    def _capture(self):
        while not self.stop.is_set():
            controls = ExitStack()
            camera = None
            try:
                device = self.device or find_rgb_device()
                camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
                if not camera.isOpened():
                    raise RuntimeError("Cannot open RGB camera " + device)
                camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
                camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                camera.set(cv2.CAP_PROP_FPS, 30)
                camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                profile = os.environ.get("SCARA_RGB_PROFILE")
                if profile:
                    # Apply after negotiation, on every reconnect. Restore before closing.
                    ok, initial = camera.read()
                    verify_rgb_stream(camera, initial if ok else None)
                    controls.enter_context(RGBControls(device).locked(json.loads(Path(profile).read_text())))
                # Discard the first second of frames after each camera open.
                ready_at = time.monotonic() + 1
                while not self.stop.is_set():
                    started = time.monotonic()
                    ok, frame = camera.read()
                    if not ok or frame is None:
                        raise RuntimeError("No RGB camera frame")
                    if started >= ready_at:
                        with self.changed:
                            self.frame, self.started_read, self.error = frame, started, ""
                            self.changed.notify_all()
            except Exception as error:
                with self.changed:
                    self.frame, self.error = None, str(error)
                    self.changed.notify_all()
            finally:
                try:
                    controls.close()
                except Exception as error:
                    with self.changed:
                        self.frame, self.error = None, str(error)
                        self.changed.notify_all()
                    print(self.error, file=sys.stderr, flush=True)
                    self.stop.set()
                finally:
                    if camera is not None:
                        camera.release()
            self.stop.wait(1)

    def fresh_frame(self):
        requested = time.monotonic()
        with self.changed:
            self.changed.wait_for(lambda: self.started_read > requested or self.error, timeout=5)
            if self.error or self.started_read <= requested:
                raise RuntimeError(self.error or "Timed out waiting for fresh RGB frame")
            return self.frame

    def close(self):
        self.stop.set()
        self.thread.join(timeout=5)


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
