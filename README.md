# scara-chess-project
An accurate mobile manipulator that plays chess.

The player moves White. The Jetson Orin Nano observes the board and chooses Black's moves. The STM32G474RBT6 drives the arm and both displays.

## Game configuration

The Jetson [arm configuration](src/scara_chess_game/config/arm.yaml) contains the November 30 rotated-board calibration for all 64 squares. J0 and J1 are output revolutions relative to the physical home reference. Set the following values before playing.

- Enter a downward Z contact depth in millimeters for each piece type. The pawn bench test used 117.5 mm. All six game values are open for tuning.
- Measure the 20 tray positions in drop order and enter each as `[j0_rev, j1_rev, depth_mm]`. Captured White pieces and Black pawns removed for promotion share this tray. The human removes captured Black pieces.
- Enter Black's queen, rook, bishop and knight reserve positions in pickup order. Reset the tray and replenish the reserves when starting a new game.
- Supply the trained model and its class mapping using the [vision manifest](src/scara_chess_vision/README.md). The camera must stay fixed after the empty-board lock. The current mount uses H1 in the upper left.

An unresolved pose or exhausted slot raises a calibration fault before the first transfer of that chess move. A promotion capture can require three transfers. The Jetson resolves all three before sending the first pair, then waits for the matching completion before sending the remaining transfer.

## Build and run

Use ROS 2 Humble and colcon on the Jetson. Dependencies include OpenCV, NumPy, yaml-cpp and a Stockfish UCI executable. The node finds Ubuntu's `/usr/games/stockfish`, the Jetson's user-local installation under `~/.local/opt/stockfish`, or `stockfish` on PATH.

```bash
cd ~/scara-chess-main
source /opt/ros/humble/setup.bash
colcon build --packages-up-to scara_chess_game
source install/setup.bash
```

Build the [RBT6 game firmware](mcu_src/chess_game_rbt6/README.md) on the Mac. The integrated image is `mcu_src/chess_game_rbt6/build/chess_game.hex`. For a physical game, the PCB must be running this image. The following commands bring up a down CAN interface at 1 Mbit/s nominal and 5 Mbit/s data, then launch all five nodes.

```bash
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
ros2 launch scara_chess_game game.launch.py model_manifest:=/path/to/model.json
```

To apply local tuning without rebuilding, pass `arm_config:=/absolute/path/to/arm.yaml` to the launch command. Close the bench camera preview before launch. Leave the board empty until OLED1 reports the board lock. Place all pieces, choose the engine Elo with the knob, then press Button 1. OLED2 announces White's turn. After each White move, press the same button. If OLED1 reports an illegal move, correct the board and press it again.

The orchestrator saves a camera-confirmed baseline before enabling White. The rules node compares the next observation against legal successors of the committed position. Stockfish receives the full UCI history. After Black moves, the Jetson verifies the observed position and updates the turn, captured-piece counts and move number. A mismatch stops the game for inspection. A fresh launch starts a new game from the initial arrangement.

## CAN-FD game protocol

Use standard identifiers with bit-rate switching. The frame header is `[2, opcode, sequence_lo, sequence_hi]`. The command and event sequence spaces are independent. Both directions echo the header and append a status byte for an ACK. Status codes are 0 accepted, 1 busy, 2 invalid and 3 fault. A command ACK is due in two seconds. An accepted MOVE waits separately for DONE with no move-duration deadline.

| CAN ID | Direction | Message |
| --- | --- | --- |
| 0x350 | Jetson → PCB | CONNECT (1), BOARD_LOCKED (2), USER_TURN (3), ILLEGAL (4), BAD_SETUP (5), MOVE (6), GAME_OVER (7), FAULT (8), METRICS (9) |
| 0x351 | PCB → Jetson | Command ACK |
| 0x352 | PCB → Jetson | SETUP (1, selected Elo), END_TURN (2), DONE (3, originating MOVE sequence), FAULT (4, fault code) |
| 0x353 | Jetson → PCB | Event ACK |

Each MOVE transfer contains seven little-endian float32 values in this order: pickup J0, pickup J1, pickup depth, placement J0, placement J1, placement depth and wrist rotation in degrees. The wrist command is CCW-positive, `360 × (ΔJ0 + ΔJ1)`. A single transfer occupies 32 bytes including the header. Two transfers occupy 64 bytes including four trailing zero bytes. The PCB raises Z, unwinds and homes before reporting DONE. The selected CAN IDs keep game messages off the servo destination addresses. [moteus addressing](https://mjbots.github.io/moteus/protocol/can/#can-id)

## Software checks

Source the built workspace on the Jetson and run the following checks.

```bash
colcon test --packages-select scara_chess_rules scara_chess_game scara_chess_io scara_chess_vision
colcon test-result --verbose
python3 src/scara_chess_game/test/game_smoke.py
python3 src/scara_chess_io/test/check_virtual_bus.py
```

The smoke test runs the real orchestrator, legal-move node and Stockfish with simulated PCB events and camera observations. It checks setup and illegal-move retries, the packed motion command, ACK and DONE ordering, board verification and the next White turn. The firmware's host simulations run separately on the Mac.
