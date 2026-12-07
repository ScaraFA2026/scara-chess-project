from pathlib import Path
import json
import time
from types import SimpleNamespace
from zipfile import ZipFile

import cv2
import numpy as np
import pytest
from camera_preview import ContinuousRGB
from training_review import ReviewQueue

from vision_processing import BoardNotVisible, PieceClassifier, crop_batch, fen_placement, lock_marker_plane


def test_review_saves_matching_observation_before_later_frames(tmp_path):
    queue = ReviewQueue(tmp_path)
    frame = np.zeros((768, 768, 3), dtype=np.uint8)
    frame[:96, :96] = [23, 51, 198]
    plane = np.diag([96., 96., 1.])
    for request_id, image in ((8, frame), (9, np.zeros_like(frame))):
        queue.remember(request_id, image, plane, "h1", "8/8/8/8/8/8/8/8", "checkpoint", 12.5)
    request = SimpleNamespace(id=8, reason="unmatched_white_move", expected_placement="")
    archive = queue.save(request)
    assert queue.save(request) == archive
    assert list(tmp_path.iterdir()) == [archive]
    with ZipFile(archive) as saved:
        assert len(saved.namelist()) == 66
        meta = json.loads(saved.read("metadata.json"))
        assert meta["request_id"] == 8 and meta["expected_placement"] is None
        assert meta["label_status"] == "unreviewed"
        for name, expected in (("frame.png", frame), ("squares/h1.png", frame[:96, :96])):
            image = cv2.imdecode(np.frombuffer(saved.read(name), np.uint8), cv2.IMREAD_COLOR)
            np.testing.assert_array_equal(image, expected)


def test_continuous_camera_delivers_new_frames_and_releases_once(monkeypatch):
    opened = []
    released = []

    class Camera:
        def __init__(self, device, backend):
            opened.append(device)

        def isOpened(self):
            return True

        def set(self, prop, value):
            return True

        def read(self):
            started = time.monotonic()
            time.sleep(0.01)
            return True, started

        def release(self):
            released.append(self)

    monkeypatch.setattr(cv2, "VideoCapture", Camera)
    stream = ContinuousRGB("/dev/test-rgb")
    try:
        first = stream.fresh_frame()
        time.sleep(0.05)
        requested = time.monotonic()
        assert first < requested <= stream.fresh_frame()
    finally:
        stream.close()
    assert opened == ["/dev/test-rgb"] and len(released) == 1


def test_camera_order_and_fen():
    # Top-left H1, moving right reaches A1. The next camera row is rank 2.
    pieces = ["."] * 64
    pieces[0], pieces[7], pieces[8], pieces[63] = "R", "K", "P", "k"
    assert fen_placement(pieces, "h1") == "k7/8/8/8/8/8/7P/K6R"
    with pytest.raises(ValueError):
        fen_placement(["."] * 63 + ["?"], "h1")


def test_warp_and_full_square_crops():
    board = np.repeat(np.repeat(np.arange(64, dtype=np.uint8).reshape(8, 8),
                               96, axis=0), 96, axis=1)
    frame = cv2.cvtColor(board, cv2.COLOR_GRAY2BGR)
    batch = crop_batch(frame, np.diag([96., 96., 1.]))
    assert batch.shape == (64, 1, 96, 96)
    assert batch.dtype == np.float32
    np.testing.assert_allclose(batch.mean(axis=(1, 2, 3)), np.arange(64) / 255, rtol=1e-6)


def test_missing_weights_fail_and_both_trained_heads_are_mapped():
    classifier = PieceClassifier("")
    with pytest.raises(RuntimeError, match="CNN weights missing"):
        classifier.classify(None)

    class Net:
        def setInput(self, batch):
            assert batch.shape[0] == 64

        def forward(self, outputs):
            assert outputs == ["pieces", "team"]
            logits = np.zeros((64, 7))
            logits[:, 1] = 2
            logits[0, 0] = 3
            return logits, np.arange(64).reshape(-1, 1) - 32

    classifier.net = Net()
    classifier.labels = list(".pnbrqk")
    classifier.outputs = ["pieces", "team"]
    classifier.positive = "black"
    labels = classifier.classify(np.empty((64, 1, 96, 96)))
    assert labels[0] == "." and labels[1] == "P" and labels[32] == "p"


def test_blank_frame_cannot_lock():
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    calibration = Path(__file__).resolve().parents[1] / "tools/realsense_color_calibration.json"
    with pytest.raises(BoardNotVisible, match="empty board"):
        lock_marker_plane(frame, calibration, 31.75, 63.0)


@pytest.mark.parametrize("fail_gain", [False, True])
def test_manual_profile_restores_controls_on_partial_failure(monkeypatch, fail_gain):
    from rgb_profile import RGBControls
    initial = dict(auto_exposure=3, exposure_time_absolute=166, gain=48,
                   white_balance_automatic=1, white_balance_temperature=4600)
    state = initial.copy()

    def v4l2(self, arg):
        if arg == "--list-ctrls":
            return "\n".join(f"{key} 0x1234 (int) : min=0 max=10000 step=1 value={val}"
                             for key,val in state.items())
        if arg.startswith("--get-ctrl="):
            name=arg.split("=")[1]
            return f"{name}: {state[name]}"
        _,name,value=arg.split("=")
        if name=="gain" and fail_gain and int(value)==0:
            raise RuntimeError("camera rejected gain")
        if name in ("gain","exposure_time_absolute"):
            assert state["auto_exposure"]==1
        if name=="white_balance_temperature":
            assert state["white_balance_automatic"]==0
        state[name]=int(value)

    monkeypatch.setattr(RGBControls, "run", v4l2)
    controls=RGBControls("/dev/mock")
    profile=controls.profile(4,controls.snapshot())
    assert profile["exposure"]==40
    if fail_gain:
        with pytest.raises(RuntimeError,match="rejected gain"):
            with controls.locked(profile):
                pytest.fail("failed control should abort")
    else:
        with controls.locked(profile):
            assert state["auto_exposure"]==1 and state["exposure_time_absolute"]==40
    assert state==initial
