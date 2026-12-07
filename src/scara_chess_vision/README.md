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

## D435 glare trial

The feature branch bundles the same V6 ONNX weights used at the demo. The camera-only trial runs from the checkout with Python 3, NumPy, OpenCV and v4l-utils on the Jetson. Run it while the game is idle and the RGB device is free. It starts by locking the grid on an empty board. At its second prompt, set up the displayed position, withdraw your hand and leave the camera and pieces fixed.

```bash
python3 src/scara_chess_vision/tools/glare_trial.py
```

The default layout is the chess starting position. Repeat the trial with a different verified board or sticker orientation using `--expected 'FEN-placement'`. Move a lamp between trials to reproduce the actual reflection. Each run saves five full-resolution lossless PNGs per setting, per-square errors, expected and predicted placements, camera control readbacks, measured frame rate and the worst occupied sticker-center near-white percentage under `~/scara-glare-trials/`. A white sticker can also have near-white pixels. Inspect the PNG and use repeated classification errors on named squares to judge the result.

The first group uses the camera as found. The other groups request fixed exposures of 8, 4 and 2 ms, freeze white balance where available, set gain to its advertised minimum and disable supported backlight compensation. The tool discovers V4L2 control names and ranges, verifies each write and restores the starting controls after each group. These settings are trial candidates. Use `--ms 12 8 6` for a brighter bracket if the darker exposures lose detail. The app verifies 640×480 YUYV and negotiated 30 fps; the recorded throughput is measured separately. YUYV retains 8-bit luma on every pixel. OpenCV decodes it to BGR and V6 receives the same grayscale and team features as during the demo. PNG preserves the decoded values. Increasing container bit depth or changing channel order after capture cannot recover glyph detail flattened by clipping. [Linux exposure controls](https://docs.kernel.org/userspace-api/media/v4l/ext-ctrls-camera.html) · [YUYV format](https://docs.kernel.org/userspace-api/media/v4l/pixfmt-packed-yuv.html)

If the room uses flickering LED or fluorescent lighting, inspect `v4l2-ctl -d DEVICE --list-ctrls-menus` for power-line frequency. Compare the local mains-frequency setting under automatic exposure if the driver offers it, and inspect a burst for horizontal bands at each manual shutter time. Leave digital sharpness, gamma and contrast at the baseline while tuning exposure. Record lighting or control changes between trials. [RealSense Viewer control reference](https://github.com/realsenseai/librealsense/wiki/Realsense-Viewer-Manual)

A winning profile can be supplied at launch using `SCARA_RGB_PROFILE=/absolute/path/to/locked_4ms.json ./run_chess.sh` after the branch has been built and sourced on the Jetson. Substitute the actual profile that worked. Omitting the variable leaves the camera controls as found. The camera-only trial does not start ROS, the game or the arm.

### Preprocessing and optics

Replay saved review bundles with `python3 src/scara_chess_vision/tools/glare_replay.py /path/to/review.zip`. Add `--dataset /path/to/benchmark_209_blocks5_650` for the paired labeled stress test. The replay compares the deployed V6 input with a mild CLAHE blend, a gamma curve, the darkest RGB channel and a bounded local log-contrast blend. CLAHE can reveal residual local contrast. A Retinex-style center/surround transform estimates gradual illumination variation. Each also changes the luminance cues used for team color, so check both colors on unaffected squares. Review ZIP expected placements are provisional. [OpenCV CLAHE](https://docs.opencv.org/4.x/d5/daf/tutorial_py_histogram_equalization.html) · [Jobson et al. on Retinex](https://ntrs.nasa.gov/api/citations/19990005051/downloads/19990005051.pdf)

A short and a long exposure of a stationary board can preserve markings over a larger brightness range. Compare predictions from the separate exposures before introducing registration and fusion. A hand or moving piece invalidates a paired exposure. Where the reflected light overwhelms the printed pattern at every shutter time, change illumination geometry, diffuse the dominant source, or test crossed polarizers on a controlled light and the RGB lens. Retune exposure after adding a polarizer. Overhead room light can still reflect around a polarized lamp setup. [Debevec and Malik on exposure bracketing](https://people.eecs.berkeley.edu/~malik/papers/debevec-malik97.pdf) · [Advanced Illumination guide to glare and polarization](https://www.advancedillumination.com/wp-content/uploads/2023/04/A-Practical-Guide-to-Machine-Vision-Lighting-Second-Edition.pdf)

Before collecting a training set, repeat the winning camera/light configuration on a second layout with both teams and the previously failing squares. If wrong or empty labels recur in unobstructed frames, keep those PNGs, settings and verified layouts as a targeted room dataset. Reserve complete layouts or sessions for evaluation.

### Offline result and live A/B

On the 31 previously held-out boards, the normal V6 pipeline identified the correct piece and team on 382/384 occupied squares. With one synthetic sharp achromatic reflection per crop, it identified 169/384. Mild CLAHE also scored 169, gamma 1.6 scored 144, darkest-channel grayscale scored 166, and the local log-contrast blend scored 185. The blend preserved 382/384 on the originals. Reducing simulated exposure by one stop gave 168/384 with the default pipeline. Attenuating only the simulated reflection by 85% gave 330/384. That last number describes a sensitivity experiment; actual polarizer or lighting gains need measurement.

The trial scores both the original and local log-contrast pipelines on each saved PNG. To select the latter in the built game, set `SCARA_GLARE_PREPROCESS=local_log_contrast`. The default remains `current`. Compare occupied pieces, empty-square false positives and team flips. The one Dec 2 rejection ZIP available locally at the start of this experiment showed a hand covering the disputed squares. Its expected position is unreviewed.

### Field replay on the 49 Jetson rejection captures

Four sessions supplied 49 archives. Of these, 35 had an unreviewed expected placement and 14 had no position reference. The tool can replay all 49. On the 35 with a reference, the following counts measure agreement, including repeated retries of the same positions.

| Pipeline | All squares / 2,240 | Expected occupied / 1,109 | Expected empty / 1,131 |
| --- | ---: | ---: | ---: |
| Deployed V6 | 2,182 | 1,076 | 1,106 |
| Always apply local contrast | 2,171 | 1,089 | 1,082 |
| Apply local contrast only to bright centers | 2,190 | 1,082 | 1,108 |

The new `highlight_log_contrast` option uses the bounded local correction only when at least 10% of the center 48×48 grayscale pixels reach 250/255. The room archives informed this rule, so they give retrospective evidence. The exposure trial now compares all three pipelines on each frame. To test the selective version in the built game, use `SCARA_GLARE_PREPROCESS=highlight_log_contrast`. Confirm the result on a fresh unobstructed layout in the room before selecting a default.
