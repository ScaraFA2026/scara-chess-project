"""Rectify a locked D435 view and classify the 64 marker tops as one batch."""

import json
from pathlib import Path

import cv2
import numpy as np

from chessboard_detection import detect_board, project, square_name
from rotation_features import radial_view
from piece_height import load_calibration, plane_at_height

CROP_SIZE = 96


class BoardNotVisible(ValueError):
    """Another view may reveal the empty playing area during board lock."""


def lock_marker_plane(frame, calibration, square_mm, marker_mm):
    matrix, _ = load_calibration(calibration, frame.shape[1], frame.shape[0])
    surface = detect_board(frame)
    if surface is None:
        raise BoardNotVisible("Show the empty board and all 49 inner corners")
    plane = plane_at_height(surface, matrix, square_mm, marker_mm)["homography"]
    outer = project(plane, ((0, 0), (8, 0), (8, 8), (0, 8)))
    if not np.isfinite(outer).all():
        raise ValueError("Invalid projection from camera calibration")
    if ((outer < 0).any() or (outer[:, 0] >= frame.shape[1]).any()
            or (outer[:, 1] >= frame.shape[0]).any()):
        raise BoardNotVisible("Piece tops extend outside the camera view")
    return plane


def rectify_board(frame, marker_to_image):
    size = 8 * CROP_SIZE
    transform = np.diag([CROP_SIZE, CROP_SIZE, 1.0]) @ np.linalg.inv(marker_to_image)
    return cv2.warpPerspective(frame, transform, (size, size), flags=cv2.INTER_LINEAR)


def crop_batch(frame, marker_to_image):
    rectified = rectify_board(frame, marker_to_image)
    gray = cv2.cvtColor(rectified.astype(np.float32) / 255.0, cv2.COLOR_BGR2GRAY)
    squares = gray.reshape(8, CROP_SIZE, 8, CROP_SIZE).transpose(0, 2, 1, 3)
    return np.ascontiguousarray(squares.reshape(64, 1, CROP_SIZE, CROP_SIZE),
                                dtype=np.float32)


def fen_placement(pieces, top_left):
    if top_left not in ("a8", "a1", "h8", "h1"):
        raise ValueError("Unknown camera orientation")
    if len(pieces) != 64 or any(p not in tuple(".pnbrqkPNBRQK") for p in pieces):
        raise ValueError("Expected 64 known square labels")
    named = {square_name(i // 8, i % 8, top_left): p for i, p in enumerate(pieces)}
    ranks = []
    for rank in "87654321":
        output, empty = "", 0
        for file in "abcdefgh":
            piece = named[file + rank]
            if piece == ".":
                empty += 1
            else:
                output += (str(empty) if empty else "") + piece
                empty = 0
        ranks.append(output + (str(empty) if empty else ""))
    return "/".join(ranks)


def gated_stretch(batch):
    """Use the lighting checkpoint's per-square 3rd and 97th percentile gate."""
    low, high = np.percentile(batch, (3, 97), axis=(-2, -1), keepdims=True).astype(np.float32)
    gain = np.minimum(2.4, 0.84 / np.maximum(high - low, 0.001))
    stretched = np.clip((batch - (low + high) * 0.5) * gain + 0.5, 0, 1)
    weight = np.clip(np.maximum((0.76 - high) / 0.20, (low - 0.24) / 0.20), 0, 1)
    return (1 - weight) * batch + weight * stretched


def local_log_contrast(batch):
    """Bounded local illumination correction, shared by replay and live V6."""
    gray = batch[:, 0]
    surround = np.stack([cv2.GaussianBlur(g, (0, 0), 10) for g in gray])
    residual = np.log(gray + .04) - np.log(surround + .04)
    return (.7 * gray + .3 * np.clip(.5 + .4 * residual, 0, 1))[:, None]


def highlight_log_contrast(batch):
    """Apply local correction only when at least 10% of the crop center is near white."""
    active = (batch[:, 0, 24:72, 24:72] >= 250 / 255).mean(axis=(1, 2)) >= .10
    if not active.any():
        return batch
    result = batch.copy()
    result[active] = local_log_contrast(batch[active])
    return result


class PieceClassifier:
    """An unset model blocks game setup. Export metadata fixes both heads' meanings."""

    def __init__(self, manifest):
        self.net = None
        self.preprocessing = "standard"
        self.checkpoint_sha256 = ""
        if not manifest:
            return
        path = Path(manifest)
        data = json.loads(path.read_text())
        self.checkpoint_sha256 = data.get("checkpoint_sha256", "")
        self.preprocessing = data.get("preprocessing", "standard")
        if self.preprocessing not in ("standard", "gated_stretch", "v6_team_rotation"):
            raise ValueError("Unknown model preprocessing: " + str(self.preprocessing))
        self.labels = list(data["piece_classes"])
        if len(self.labels) != 7 or set(self.labels) != set(".pnbrqk"):
            raise ValueError("piece_classes must contain .pnbrqk in training class order")
        self.positive = data["positive_team"]
        if self.positive not in ("white", "black"):
            raise ValueError("positive_team must be white or black")
        self.outputs = [data["piece_logits"], data["team_logit"]]
        self.net = cv2.dnn.readNetFromONNX(str(path.parent / data["model"]))

    def logits(self, batch):
        if self.net is None:
            raise RuntimeError("CNN weights missing")
        views = batch if self.preprocessing == "standard" else gated_stretch(batch)
        if self.preprocessing == "v6_team_rotation":
            scores = []
            for turns in range(4):
                rotated = np.rot90(views, turns, axes=(-2, -1))
                self.net.setInput(np.ascontiguousarray(rotated))
                scores.append(self.net.forward(self.outputs[0]))
            piece = sum(scores) / 4
            self.net.setInput(np.stack([radial_view(gray) for gray in batch[:, 0]])[:, None])
            team = self.net.forward(self.outputs[1])
        else:
            self.net.setInput(views)
            piece, team = self.net.forward(self.outputs)
        if piece.shape != (64, 7) or team.size != 64:
            raise ValueError("CNN must return 64x7 piece logits and 64 team logits")
        if not (np.isfinite(piece).all() and np.isfinite(team).all()):
            raise ValueError("CNN returned invalid logits")
        return piece, team

    def classify(self, batch):
        piece, team = self.logits(batch)
        white = (team.reshape(64) >= 0) == (self.positive == "white")
        return [self.labels[i].upper() if w else self.labels[i]
                for i, w in zip(piece.argmax(axis=1), white)]
