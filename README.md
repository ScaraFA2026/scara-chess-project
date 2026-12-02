# scara-chess-project
An accurate mobile manipulator that plays chess.

The player moves White. The Jetson Orin Nano observes the board and chooses Black's moves. The STM32G474RBT6 drives the arm and both displays.

## Physical game readiness

The trained v6 classifier is available. Physical game commissioning is still pending.

- [ ] Verify the D435 recognizes the final pieces under game lighting.
- [ ] Confirm physical pickup and release for all six provisional piece depths.
- [x] Configure T2–T23 to use the carried piece’s board contact depth.
- [x] Reserve T1 for Black’s spare queen and T24 for White’s spare queen.
- [ ] Flash the integrated image for the installed controller, check clearance carrying the tallest piece across the occupied board, and observe a physical game through setup, White's move, Black's reply and board verification. Exercise physical capture and promotion with the final fixtures.

## Game configuration

The Jetson [arm configuration](src/scara_chess_game/config/arm.yaml) contains the November 30 rotated-board calibration for all 64 squares. J0 and J1 are output revolutions relative to the physical home reference. Set the following values before playing.

- Under `depth_mm`, enter downward Z contact depths in millimeters for pawn (`p`), knight (`n`), bishop (`b`), rook (`r`), queen (`q`) and king (`k`). The December 1 values are provisional pending physical confirmation.
- The 22 tray positions T2–T23 are in drop order, each stored as `[j0_rev, j1_rev, piece]`. The planner resolves `piece` from the carried piece’s contact depth. A numeric third value specifies an absolute depth in millimeters. Captured White pieces and Black pawns removed for promotion share this tray. The human removes captured Black pieces.
- Both sides promote to queens. Load a Black queen at T1 and a White queen at T24. On White’s promotion, the player replaces the pawn with the White queen before pressing the knob. The arm takes Black’s queen from T1 at the queen contact depth (currently 104 mm). Set `promotion_reserves.q` to `[]` if T1 starts empty. Reset the tray and replenish the reserves for a new game.
- Supply the trained model and its class mapping using the [vision manifest](src/scara_chess_vision/README.md). The camera must stay fixed after the empty-board lock. The current mount uses H1 in the upper left.

Once Black has used the spare at T1, the arm moves the promoting pawn onto the promotion square and leaves it in play. When the camera verifies the move, OLED3 lists the square under “Pawn plays queen.” The camera continues to recognize the pawn shape and the arm uses pawn contact depth. The rules and Stockfish treat it as a queen. The displayed square follows each verified move until White captures it, earning credit for a queen. Multiple pawn-shaped queens can be in play at once.

On a capture-promotion, Black clears the captured White piece into the next tray slot first. With a physical reserve, the arm moves the Black pawn to the following slot and brings the reserve piece to the promotion square. With a pawn playing queen, the pawn goes directly to that square. The Jetson checks every required pose and slot before sending the first transfer.

## Build and run

Use ROS 2 Humble and colcon on the Jetson. Dependencies include OpenCV, NumPy, yaml-cpp and a Stockfish UCI executable. The node finds Ubuntu's `/usr/games/stockfish`, the Jetson's user-local installation under `~/.local/opt/stockfish`, or `stockfish` on PATH.

```bash
cd ~/scara-chess-main
source /opt/ros/humble/setup.bash
colcon build --packages-up-to scara_chess_game
source install/setup.bash
```

Build and flash the firmware for the controller installed on the robot.

| Flash target | Build from the repository root | Game image |
| --- | --- | --- |
| [PCB (STM32G474RBT6)](mcu_src/chess_game_rbt6/README.md) | `python3 mcu_src/chess_game_rbt6/build.py` | `mcu_src/chess_game_rbt6/build/chess_game.hex` |
| [Dev board (NUCLEO-G474RE)](dev_board_src/README.md) | `python3 dev_board_src/build.py` | `dev_board_src/build/chess_game_nucleo_g474re.hex` |

On the Mac, `./scripts/flash_pcb.sh` builds the RBT6 image, selects the external PCB probe, verifies the flash size, programs and resets the board. Use `--build-only` to build without programming.

On the Jetson, start the game with `./run_chess.sh` from this repository. The script loads ROS and the workspace, verifies the rotation-trained v6 weights and preprocessing at `~/.local/share/scara-chess/v6-team-rotation/model.json`, selects the attached mjbots USB adapter or native CAN, and launches the game and inference preview. Set `SCARA_CAN_INTERFACE` to select a specific device. The mjbots adapter must already be in normal bus-on mode at 1 Mbit/s nominal and 5 Mbit/s data. The USB transport uses the [mjbots fdcanusb serial protocol](https://github.com/mjbots/fdcanusb#can).

The preview runs on Jetson loopback port 8765. The script opens RViz on a graphical Jetson terminal, with the annotated camera stream on `/chess/vision/annotated`. From the Mac, run `ssh -N -L 8765:127.0.0.1:8765 nithin-jetson-orin` and open [the live inference view](http://127.0.0.1:8765). The view shows board-lock status, all 64 predictions, and the observed FEN placement. Preview frames are independent of knob presses.

To apply local tuning without rebuilding, pass `arm_config:=/absolute/path/to/arm.yaml` to the launch command. Close the bench camera preview before launch. Leave the board empty until OLED3 reports the board lock. Place all pieces, turn the knob clockwise to raise Stockfish Elo or counterclockwise to lower it (50 per detent, 1350–2850), then briefly press the knob. OLED3 announces White's turn. After each White move, briefly press the knob. If OLED3 reports an illegal move, correct the board and press it again.

The orchestrator saves a camera-confirmed baseline before enabling White. The rules node compares the next observation against legal successors of the committed position. Stockfish receives the full UCI history. After Black moves, the Jetson verifies the observed position and updates the turn, captured-piece counts and move number. A mismatch pauses verification. Check the physical position and briefly press the knob to take a fresh image. Once it matches, play continues from the same move. After the initial board lock, hold the knob for 1.2 seconds while the arm is idle to return to new-game setup. The camera keeps its grid. Restore the starting pieces, clear the capture tray, restore the promotion reserves, select Elo, then briefly press the knob. Latched arm faults still require hardware recovery. A fresh launcher process requires a new board lock.

## Follow one physical game

| At the board | Expected behavior |
| --- | --- |
| Launch with the D435 fixed above the empty board. | OLED3 reports the Jetson connection. The camera retries while it needs a clear view of all 49 inside corners. OLED3 then invites you to place the pieces. |
| Place the standard starting position, choose Elo and briefly press the knob. | A valid arrangement enables White. A misplaced or missing piece leaves setup open for a corrected submission. |
| Make a complete White move, remove any captured Black piece and briefly press the knob. | The legal-move node replays the history, generates legal successors and compares the entire observed board. On rejection, correct the board to one legal move from the previous position and press again. |
| Leave the board available to Black. | Stockfish chooses a move. The arm homes, picks, lifts, transfers, releases and returns home. For a capture it clears the captured piece first. The Jetson waits for the matching DONE, then requests a new picture. |
| Read OLED3. | A verified position enables the next White turn or shows the game result. On a position mismatch, check the board and briefly press the knob to verify again. The arm stays idle during the retry. |

The [Jetson game controller](src/scara_chess_game/src/orchestrator.cpp), [PCB game controller](mcu_src/chess_game_rbt6/Game/game.c) and [arm motion sequence](mcu_src/chess_game_rbt6/Game/motion.c) each own a different part of this loop. White's camera-to-move matching is implemented in the [rules adapter](src/scara_chess_rules/include/scara_chess_rules/chess_rules.hpp) using the [vendored chess-library](src/scara_chess_rules/third_party/chess-library).

For the first hardware session, build and program the selected controller image from the Mac while the actuators are unpowered. In STM32CubeProgrammer, connect the board over ST-LINK/SWD, select the generated Intel HEX and enable verification. On the Jetson, close any camera preview, bring up CAN and check `ip -details link show can0` for FD operation and the two configured bitrates. Check that the gripper carrying the tallest piece clears the occupied board and frame before running a loaded transfer.

For commissioning, first verify the empty-board lock and the rejection of a starting position with one pawn missing. Replace the pawn and confirm White's turn. Then check a non-capture through grip, release, home, camera verification and the return to White. Check that an actual capture clears the destination into tray position 1 before Black places its piece. Verify promotion reserve pickup and pawn disposal with the measured poses before relying on them in a game.

To follow a turn from a second sourced Jetson terminal, run `ros2 topic echo /chess/pcb/event` for button and completion events, `ros2 topic echo /chess/rules/result` for the recognized White move, or `ros2 topic echo /chess/engine/result` for Stockfish's reply and expected position. The launch terminal shows the detailed cause of a calibration, camera or motion-verification fault. On a terminal fault, inspect the physical board, gripper and tray before resetting for a fresh game.

## CAN-FD game protocol

Use standard identifiers with bit-rate switching. The frame header is `[2, opcode, sequence_lo, sequence_hi]`. The command and event sequence spaces are independent. Both directions echo the header and append a status byte for an ACK. Status codes are 0 accepted, 1 busy, 2 invalid and 3 fault. A command ACK is due in two seconds. An accepted MOVE waits separately for DONE with no move-duration deadline.

| CAN ID | Direction | Message |
| --- | --- | --- |
| 0x350 | Jetson → PCB | CONNECT (1), BOARD_LOCKED (2), USER_TURN (3), ILLEGAL (4), BAD_SETUP (5), MOVE (6), GAME_OVER (7), FAULT (8), METRICS (9), NEW_GAME (10) |
| 0x351 | PCB → Jetson | Command ACK |
| 0x352 | PCB → Jetson | SETUP (1, selected Elo), END_TURN (2), DONE (3, originating MOVE sequence), FAULT (4, fault code), NEW_GAME (5, encoder hold) |
| 0x353 | Jetson → PCB | Event ACK |

Each MOVE transfer contains seven little-endian float32 values in this order: pickup J0, pickup J1, pickup depth, placement J0, placement J1, placement depth and wrist rotation in degrees. The wrist command is CCW-positive, `360 × (ΔJ0 + ΔJ1)`. A single transfer occupies 32 bytes including the header. Two transfers occupy 64 bytes including four trailing zero bytes. The PCB raises Z, unwinds and homes before reporting DONE. The selected CAN IDs keep game messages off the servo destination addresses. [moteus addressing](https://mjbots.github.io/moteus/protocol/can/#can-id)

METRICS carries ten capture counts and a little-endian 16-bit fullmove number. When pawns represent Black queens, eight additional bytes mark their squares for OLED3. The first byte covers rank 1 and bit 0 covers file a. A 16-byte frame, including the header, clears the list. A 24-byte frame replaces it.

## Software checks

Source the built workspace on the Jetson and run the following checks.

```bash
colcon test --packages-select scara_chess_rules scara_chess_game scara_chess_io scara_chess_vision
colcon test-result --verbose
python3 src/scara_chess_game/test/game_smoke.py
python3 src/scara_chess_io/test/check_virtual_bus.py
python3 src/scara_chess_game/test/full_game.py
python3 src/scara_chess_game/test/full_game.py --specials
python3 src/scara_chess_game/test/full_game.py --proxy
```

The smoke test runs the real orchestrator, legal-move node and Stockfish with simulated PCB events and camera observations. It checks setup and illegal-move retries, the packed motion command, ACK and DONE ordering, board verification and the next White turn. The firmware's host simulations run separately on the Mac.

The full-game test compiles the STM32 game and motion code for the Jetson CPU and connects it to the ROS nodes through a private virtual CAN-FD interface. A second Stockfish process plays White. Simulated magnet edges pick pieces off squares and put them on destination squares or tray slots. The vision node locks a rendered board, crops its squares and runs a small deterministic ONNX test model. The test reports completed turns and transfers when the firmware displays a game result. Its model and poses live exclusively in the test fixture. For the physical game, supply the team's trained model and measured poses.

The `--specials` run exercises Black castling, en passant and a capture-promotion to a physical reserve queen. It checks all three transfers for that promotion. The captured White piece goes into the next tray slot, the Black pawn goes into the following slot, and the reserve queen goes onto the promotion square.

The `--proxy` run starts with zero spare queens. Black captures a knight and promotes on b1. The pawn-shaped queen then captures on b3, where White captures it in turn. The test checks the physical pawn label, logical queen identity, pawn contact depths, tray contents, displayed squares, queen capture credit and the next turn.
