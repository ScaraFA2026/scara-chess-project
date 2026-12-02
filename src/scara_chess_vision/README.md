# Board observations

The camera must stay fixed from calibration through play. During empty-board setup, the game keeps searching until the playing area is visible. An unreadable camera or invalid calibration raises a vision fault on OLED3. At startup the node opens the RealSense RGB stream and keeps reading at 30 fps so auto-exposure can settle. On a lock request it finds the empty board's 7×7 inner corners, and projects the common piece-top plane 63 mm above its 31.75 mm squares. The default mount has H1 at image top-left. The included intrinsics are for the team's D435 at 640×480. Set `calibration_file` when using another camera. Close any standalone camera capture tool so the ROS node can open the RGB device.

Each capture waits for a new camera frame, warps the locked top plane to 768×768, then passes all 64 grayscale 96×96 crops to the classifier in a single float32 batch. The observation carries FEN piece placement in rank 8 to rank 1 order. The rules node supplies the rest of the game state.

## Supplying the trained model

Board locking works before weights are available. Capture returns `CNN weights missing` until `model_manifest` points to the trained ONNX export's JSON metadata. For example, an export with `pieces` and `team` as its named output tensors could use this file next to `chess.onnx`:

```json
{
  "model": "chess.onnx",
  "piece_logits": "pieces",
  "team_logit": "team",
  "piece_classes": [".", "p", "n", "b", "r", "q", "k"],
  "positive_team": "white"
}
```

Use the class order and binary-label polarity from training. The current team-rotation v6 manifest selects `"preprocessing": "v6_team_rotation"`. The piece head averages logits from four quarter-turn views of each contrast-adjusted square. The team head reads radial luminance and local-contrast features from the original square. The earlier lighting-trained v6 manifest selects `"preprocessing": "gated_stretch"`. This adjusts each grayscale square using its 3rd and 97th percentiles before inference. Older manifests default to standard preprocessing. The ONNX network consumes a 64×1×96×96 input with values in [0,1] and produces 64×7 raw piece logits plus one raw team logit per square. The inference adapter in `scripts/vision_processing.py` currently uses OpenCV DNN on the CPU. Model validation and target latency measurement require the team's exported weights.

The unchanged bench preview, camera calibration, and board-geometry helpers are in `tools/`. Example for the original Jetson display:

```bash
python3 tools/chessboard_detection.py --top-left h1
```

## Reviewing game captures

Rejected setup checks, unmatched White moves and post-robot position mismatches automatically save the corresponding camera frame in `~/.local/share/scara-chess/training-review/` on the Jetson. Each completed ZIP contains an unannotated PNG, 64 color crops named by square, and metadata with the observation ID, time, session, camera grid, model checkpoint, prediction and available expected position. For an unmatched White move, the intended position is unknown.

The project Mac pulls completed archives every 30 seconds while logged in and connected, into `~/scara-vision-lab/exports/jetson_review/inbox/`. Review the actual pieces before labeling crops for training. The expected position describes the game state and can differ from the physical board.
