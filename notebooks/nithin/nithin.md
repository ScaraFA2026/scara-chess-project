<hgroup>
 <h1 style="text-align: center;">Nithin Durgam Lab Notebook ECE445</h1>
 <p>Tracking Work done by: Date, Objectives, and Record of What was Done</p>
</hgroup>



## Date: 9/17

### Objectives

- Build Out High Level Flowchart of Chess Project
- Research Open Source Chess Engines

### Results

- Decided to use stockfish and send commands with the UCI interface
- Built out High Level Software Flowchart & Primitive FSM


**Preliminary Game Logic**
![Game Logic](./ece445_software_first_flowchart.png)

**Preliminary Startup Logic** 
![Startup Logic](./ece445_software_first_flowchart.png)

## Date: 9/20

### Objectives

- Create and Decide Repo Structure
- Find/Shop for Initially Agreed Upon components
- Setup CubeMX for STM32 Based on Shopped Components
 


### Results

- Decided Upon Repo Structure
- Finished Componenent Selection
- CubeMX for STM32 Finished with Frequency per Peripheral Sorted out 
- Figured out Rigorous Testing Structure for AS5048A encoders non-linear offset issues
- Switched from all stepper motor architecture to a BLDC for j0 and j1 and stepper for j2 architecture. This is because BLDC will provide higher accuracy.
- Considering a 3:1 belt timing reduction to reduce the output error



**CUBEMX PINOUT**

![CubeMX Pinout](./prelim_stm32_pinout.png)

**Magnetic Encoder Non-Linear Offset Prelimnary Idea**

Output encoder readings to a terminal while rotating each joint and utilize dowel pins at known ground truth positions and read encoder input. 
Take average value and store it into a Look up Table. Make the lookup table sparse since we want quick lookups without eating up too much memory. 
Use Linear interpolation on joint angles to reason about error. 
For example, if a 10 degree encoder reading is 0.3 offset and a 20 degree encoder reading is 0.1 offset and we want to know the angle at a 14 degree encoder reading give the offset 6 wait at 0.3 degrees and 4 wait at 0.1 degree offset.

**Full Arm Error Reasoning**

Assuming that we can get the LUT to be accurate within 0.05 degrees offset as promised in the AS5048A data sheet we can get within 0.08 degrees of accuracy. 
With the motors being +/- 0.25 degrees backlash but with a simple belt reduction it can be reduced to +/- 0.05 degrees (5:1 reduction). 
Mechanically we can be off by ~0.6 mm and electrically ~0.8mm giving the software/vision in particular ~1.5mm of play which would be massive.

## September 21 – December 2, 2026 · Project retrospective

Added December 3, following my September 20 entry. Each week has three topic entries. Dates identify the source, build, or test in Central time. Several entries share a date when the same design review or bench run answered more than one question.

### September 21–27

#### September 26 · What the arm had to demonstrate

**Objective.** Give the team a physical task we could evaluate.

**Record.** The team contract carried forward the September 18 proposal to pick up a chess piece, transport it over a populated board, and release it on a specified square. The board gave us known targets and a visible way to spot a disturbed neighbor. Autonomous play against a person was the extension. Source — Team 8, *Accurate Pick and Place Arm*, proposal §1.2, and the September 26 team contract.

#### September 26 · Acceptance targets

**Objective.** Give positioning, recognition, and handling their own tests.

**Record.** Our contract set a ±3 mm positioning goal, at least 90% piece-identification recall, at least 90% successful pick-and-place attempts, and a 50 Hz minimum joint-control loop. A correct camera label, a repeatable return to zero, and a successfully transferred piece would each answer a different engineering question. These were the targets we signed that week.

#### September 26 · Firmware and hardware responsibilities

**Objective.** Decide who owned the interfaces that crossed subsystem boundaries.

**Record.** My responsibilities covered firmware, motor control, sensor processing, kinematics, and vision. Ian and I shared the sensor and firmware integration work. Ian focused on the electrical interfaces and PCB, while Michael led mechanical design and physical integration. The team contract also assigned decisions affecting several subsystems to the team. This mattered for the wrist, where drive direction, firmware sign, and the camera’s view all had to agree.

### September 28 – October 4

#### October 2 · Baseline move sequence

**Objective.** Specify what one complete move should do before adding chess rules.

**Record.** In our design document we chose a predefined source and destination for the baseline demo. The overhead camera established the board state. The Jetson planned the move, and the STM32 sequenced the joints and magnet. This let us debug a fixed transfer before adding Stockfish and human turns. See *Accurate Pick and Place Arm*, design document §§1.2 and 2.5. [Original game flowchart](./ece445_software_first_flowchart.png)

#### October 2 · Horizontal error budget

**Objective.** Estimate how much joint error the 3 mm positioning requirement could tolerate.

**Record.** With two nominal 250 mm links, a base-angle error affects both links, while elbow error acts over the second link. Our conservative endpoint estimate was **Equation 1**, `e_joint ≤ (L0 + L1)|δθ0| + L1|δθ1|`, using radians. At 0.10° per joint this allocates 1.309 mm to the joints. Adding 0.500 mm for structure, 1.000 mm for vision localization, and 0.100 mm for numerical effects gives 2.909 mm. That was a design budget for subsequent measurement. See design document §2.6.2, Table 4.

#### October 2 · How to score a transfer

**Objective.** Define a successful attempt so two observers could score the same move consistently.

**Record.** We specified that the intended piece must arrive upright on the requested square without a drop, contact that disturbed neighbors, or manual intervention. The proposed test called for 100 predefined attempts across all six piece types, both colors, and near, central, and far squares. Vision recall had its own labeled verification set. See design document §1.4, requirements HLR-2 and HLR-3.

### October 5–11

#### October 10 · Planar motor interface

**Objective.** Get the STM32 side of the planar joint controller to compile.

**Record.** I built the first QDD joint interface before adding external encoder calibration. That gave us a firmware target for bringing up the motor bus and inspecting commands. This revision documented a compile result. Motor motion and feedback were still bench tasks (`209e512`).

#### October 10–11 · Wrist driver and step pulses

**Objective.** Establish communication with the wrist driver before commanding rotation.

**Record.** I added an SPI test for the end-effector driver on October 10. The next revision updated the CubeMX assignments and added NEMA14 stepping code for the demo. That gave us separate checks for receiving a driver reply and issuing a step command (`2c895c0`, `c0da597`).

#### October 11 · Arm state machine and CAN commands

**Objective.** Route an incoming motion command into the arm firmware.

**Record.** I added the SCARA interface, fixed compilation errors, and connected the finite-state machine to CAN. A joint command now had a path into the pickup sequence. The revision was marked ready for debugging, with command acceptance and actuator behavior still to be checked on hardware (`9a24389`, `5ac9624`, `2dace1d`).

### October 12–18

#### October 12 · Breadboard integration

**Objective.** Put the pin assignments, actuator interfaces, and startup code into one demo build.

**Record.** Michael integrated the pinout and embedded updates into the breadboard-demo revision. The merge brought the hardware-specific initialization and motion state machine together, giving the team one image to debug (`c264395`, `02c5560`).

#### October 12 · CAN receive behavior

**Objective.** Make it possible to tell why a command did or did not start the arm.

**Record.** The breadboard revision drained receive FIFO1, reported overflow, and printed each standard frame’s identifier, length, and current state. A joint-position command could start PICK only from READY with at least 24 bytes. This gave us a concrete distinction between receiving a frame and being ready to use it (`c264395`, `scara_fsm.c`).

#### October 12 · End-effector diagnostics

**Objective.** Make a malformed step command easier to diagnose at the bench.

**Record.** I refactored the wrist code to give distinct diagnostics for a missing driver object, missing timer handle, zero pulses, and counts above 65,536. The helper’s driver argument needed a follow-up build fix, recorded below on October 28 (`ed0f2b7`).

### October 19–25

#### October 21 · Independent lift and wrist control

**Objective.** Fit a second stepper channel onto the NUCLEO-G474RE without coupling its signals to the first.

**Record.** I revised the pin map for separate step, direction, enable, and chip-select lines and removed pin conflicts on the development board. The two drivers could share SPI while the lift and wrist were enabled independently (`9c6d2af`). Figure 1 preserves the development-board pinout drawing from the notebook.

![STM32 pin assignments in the notebook’s revised CubeMX drawing](./new_stm32_pinout.png)

*Figure 1. Development-board pinout. The December 1 entry records the later PCB switch wiring.*

#### October 22 · Human inputs, displays, and encoders

**Objective.** Exercise each peripheral independently before running the combined test.

**Record.** I added selectable tests for two debounced buttons, the rotary encoder and its push switch, three SPI OLEDs, the 90-pixel LED strip, Hall inputs, and two AS5048A encoders. The encoder test deliberately provoked and cleared a parity error. A disconnected device with a stuck-low return could otherwise look like a valid zero. The comprehensive mode displayed status and instrumented the control loop (`04a4bf6`, `051740a`, `31ac05b`).

The tests gave the operator a way to repeat one input or output while watching its response. Holding a button produced one event per press, and rotary decoding sampled the two phase inputs at 1 ms intervals. Three independent chip selects let us label and exercise each OLED on the shared SPI bus. The LED test stepped through red, green, blue, white, and off. Those visible patterns made swapped connections and an unresponsive output easier to locate before the combined run.

#### October 22–25 · Motor-bus and stepper tests

**Objective.** Distinguish a communication fault from a driver fault or an incomplete move.

**Record.** The stepper tests read back configuration and enable state, then commanded 256 pulses at 500 Hz in each direction. On the QDD bus I corrected field ordering and CAN-FD padding and waited for a confirmed STOP. By October 25 we had a successful bench run of the available components and a combined run. Digital Hall sensors were unavailable and magnet pickup was still open. The PCB designer handoff documented the pin map, power domains, reserved inputs, and buck-converter check (`dd76397`, `4168d9f`, `f2f9ed5`).

The motor bus used CAN-FD at 1 Mbit/s arbitration and 5 Mbit/s data. Adding watchdog and motion-limit fields to the QDD commands made the requested behavior explicit. Stepper diagnostics included chip identification, configuration readback, and actual enable/direction input status. A completed pulse burst established that the controller generated the requested count. Loaded travel and holding still depended on the motor, screw, and assembly.

### October 26 – November 1

#### October 28 · Pinout merged into main

**Objective.** Keep the main firmware build aligned with our revised controller connections.

**Record.** I brought the updated pinout onto main. This gave the application and generated peripheral configuration a common revision for subsequent work on the joint and end-effector interfaces (`4e1b979`, `09bdc50`).

#### October 28 · Fixing the merged build

**Objective.** Restore compilation after the end-effector and pin-assignment changes.

**Record.** The step validation helper referred to the driver object without taking it as an argument, and the initialization code still used an obsolete enable-pin name. I passed the driver object into the helper and switched initialization to the J2-specific enable signal. The build artifacts in `7cfe042` record the rebuilt application.

#### October 29 · Continuous magnet test

**Objective.** Keep the magnet energized long enough to inspect its behavior with a piece in place.

**Record.** The earlier one-shot test ended quickly, which made it hard to distinguish a missed pulse from inadequate contact. I added a selectable mode that held the MOSFET output on after a one-second startup delay. That gave us a steady bench condition before introducing lift motion or release timing (`b99a63d`).

### November 2–8

#### November 2 · PCB routing review

**Objective.** Catch layout and connector faults before assembling the custom controller.

**Record.** The team’s C.2 board review documented a repaired BOOT0 connection, a shorter SPI3 clock run to its series resistor, and a reset via moved off a component pad. The final KiCad audit reported zero electrical-rule violations, design-rule violations, and open connections. The review checked 138 cable connector assignments against the pin map. These were layout checks. The physical two-motor PCB run came on November 15. Source — *SCARA Controller C.2 Routed Board Review*, November 2.

#### November 3 · Lift direction, calibration, and magnetic pickup

**Objective.** Lower to the piece, pick it up, and lift it without reversing the vertical axis.

**Record.** A lower command initially moved the lift upward. We corrected the direction and confirmed that the magnet physically picked up a piece. **Equation 2** converts the lead screw to pulses. The conversion is `200 full steps/rev × 16 microsteps / (8 mm/rev) = 400 pulses/mm`. At 8,000 pulses/s a 70 mm command takes 3.5 s at the configured rate. This is calculated travel time. The lift used counted steps (`bc057de`, November 3 progress handoff).

#### November 3 · Repeatable return and release

**Objective.** Run the same move again from a consistent reference.

**Record.** Button 1 started a cycle that captured both QDD positions, lowered and energized the magnet, lifted, transferred, released, and returned. Button 2 requested a halt. We added a five-second release dwell after observing that a piece could cling after switch-off. Later cycles reused the original joint references, which made accumulated return error visible. This demo established the setup for the later dial-gauge measurement.

We stored the lift position as an integer pulse coordinate. Each subsequent move used the difference between its target and the stored coordinate, which avoided accumulating rounding error from repeated millimeter conversions. The QDD references similarly stayed tied to the first captured starting positions. Keeping those references stable made the same physical marker useful across repeated cycles.

### November 9–15

#### November 11 · Jetson request and arm completion

**Objective.** Let the Jetson distinguish an accepted transfer from a completed one.

**Record.** I integrated homing, lift, wrist rotation, and magnet timing into one motion state machine and added a Python CAN-FD client. An accepted MOVE received an immediate acknowledgement. DONE followed release, return home, and wrist unwind. A busy controller rejected another move. On halt, the controller held the magnet state to avoid deliberately dropping a carried piece. Host tests exercised the sequence and fault paths (`79532f2`, `d2c6ad7`).

The lift had to reach carrying height before the planar joints received their transfer targets. Both QDDs continued receiving service during lift motion and magnet dwell, since a long wait in another actuator’s code could otherwise interrupt their command refresh. Busy requests were discarded or rejected, and a held start button could not queue several moves. These constraints made the sequence repeatable when the host and operator acted at different times. The November 11 feature revision is `d2c6ad7`.

#### November 14 · Moving the tests onto the custom controller

**Objective.** Exercise the assembled-arm interfaces on the STM32G474RBT6 PCB.

**Record.** We retargeted the component tests and progress demo, adapting the startup, linker configuration, and pin assignments. We also built an isolated end-effector pickup and rotation preset so the lift, wrist, and magnet could be exercised without dispatching a planar move (`068ec3c`, `dd1cba1`, `97e286a`).

#### November 15 · Two-motor bench result

**Objective.** Verify that both QDDs could reach a target, return, and report STOP through the PCB.

**Record.** During bring-up the motors had answered the computer adapter while the PCB path was unreliable. A transceiver mode pin needed grounding. Separately, a ±0.25° arrival gate timed out on ID 2 with a reported 0.443° residual. Using a ±1° gate and a stability check, both motors completed +36°, return, −36°, return and reported STOP with fault 0. ID 1 returned 369/369 replies and ID 2 returned 295/295. The independent tool-position measurement is recorded the week of November 23 (`814bbaf`).

### November 16–22

#### November 17 · Comparing the custom CNNs

**Objective.** Compare ways to recognize a sticker’s piece type without losing its color information.

**Record.** The November 17 comparison included our earlier V1–V4 work. Our fully custom V3 combined max-pooled and average-pooled features in a 128-unit hidden layer. A separate branch classified team color on occupied squares. On the original same-session validation set of 673 crops, V3 scored 86.9% piece accuracy and 99.5% team accuracy on occupied crops. V4 added a seven-unit hidden layer and scored 79.9% piece accuracy on the same set. Source — vision lab, `custom_cnn/README.md` and `exports/historical_validation/comparison.csv`.

#### November 17 · Testing separate piece and color predictions

**Objective.** Test whether a different piece classifier could use the color features our team had already trained.

**Record.** V5 trained a YOLOv8n-derived piece classifier from scratch. The original V6 combined its piece branch with V3’s trained team branch. On the same 673 validation crops, that composition gave 95.4% piece accuracy and 99.5% occupied-square team accuracy. Keeping separate scores helped us see which branch contributed each result. Later lighting and rotation trials used a different V6 checkpoint. Source — vision lab, `model_v6/components.json` and the historical validation comparison.

#### November 22 · Testing the switch-homing logic

**Objective.** Establish a reproducible joint reference with normally open mechanical switches.

**Record.** A switch press pulled the input low and requested a QDD stop. The controller could then use the reported position as a local reference. On November 22 the disarmed and positive-direction homing builds passed. Host tests covered an already-pressed switch, contact bounce, missing or malformed replies, and timeouts. Those tests exercised firmware response before the final physical directions were selected. Source — RBT6 component-test README, November 22 validation record.

### November 23–29

#### November 24 · Capturing all 64 squares

**Objective.** Store usable joint targets even when the motor readings at startup were nonzero.

**Record.** With J0/base on CAN ID 2 and J1/elbow on ID 1, we positioned the tool by hand and used the Mac plus mjbots USB CAN-FD adapter to sample both joints. We recorded 50 paired samples at startup and 50 at each square, or 6,500 individual readings. **Equation 3** is applied to each joint. We used `relative(square) = mean(square) − mean(startup)`, then `target(square) = fresh_home + relative(square)`. This removes the startup offset once. In capture `20261124T233440Z-cf12b268`, A1 was `(+0.10442, +0.04704)` and H8 was `(+0.34691, −0.15700)` output revolutions.

The collector queried position while we moved the powered arm by hand. Each capture averaged a one-second window of paired joint readings and retained the startup offsets separately. The recorded captures had 50 valid pairs per square, so both joint coordinates came from the same sampling window. Keeping the raw readings allowed us to inspect a capture before generating a playback table. After rotating the board on November 30, we captured a new table for that physical orientation. [Game square table](../../src/scara_chess_game/config/arm.yaml)

#### By November 29 · Carrying a pawn without twisting it

**Objective.** Transfer from A1 to H8 while keeping the piece’s orientation fixed relative to the board.

**Record.** The preset approached with Z raised, lowered 117.5 mm, energized the magnet, lifted 40 mm, transferred, and released at the destination. Both planar rotations turn the wrist mount. **Equation 4** gives the compensation in one sign convention, `Δwrist = −(ΔJ0 + ΔJ1)`. The November 24 coordinates give 13.84° net clockwise rotation from A1 to H8, so we commanded 13.84° counterclockwise during the move. Wrist position was inferred from step count. We also built shuffled and ordered square tours to exercise successive targets. Source — November 29 presentation handoff, §§5–6.

The orientation correction came from the sum of both joint changes because the elbow rotates relative to the first link. With a 0.9° wrist motor at 16 microsteps and direct drive, one revolution requires 6,400 pulses. The 13.84° correction rounds to about 246 pulses. A 1.8° motor would require about 123 pulses for the same commanded angle, which explains why confirming the installed motor’s full-step angle mattered to later testing.

#### By November 29 · Restarting Z and measuring return repeatability

**Objective.** Diagnose the lift after homing and quantify the arm’s return to its reference.

**Record.** When the arm reached A1 but Z would not lower, the debugger showed that TIM1 PWM was still BUSY. Calling the HAL PWM stop routine let the next burst start. To reject a brief false home indication, Z paused at the first low input and required 20 ms continuously low to accept it. By the presentation review the team had demonstrated physical pickup, transfer, and placement. In a separate dial-gauge experiment, roughly 100 returns to the zero reference had a reported worst-case error within 3 mm. The count refers to zeroing cycles. Source — November 29 presentation notes, *What the arm demonstrated*.

### November 30 – December 2 morning

#### November 30 · Camera, rules, and physical move planning

**Objective.** Translate an observed White move into a legal Black reply and calibrated arm targets.

**Record.** The D435 pipeline found the empty board’s 7 × 7 inner corners and projected a plane 63 mm above its 31.75 mm squares to align the tops of the pieces. Warping to 768 × 768 pixels gave 64 crops of 96 × 96. The Mac collection and review tools associated each sticker crop with its original photo. We captured a new joint table for the rotated board and integrated the ROS 2 game loop in Figure 2. Stockfish received the move history, and the planner used the calibrated squares to construct the reply. Full-game simulations exercised ordinary play, castling, en passant, and promotions using the compiled controller, virtual CAN-FD, and rendered boards. [Vision and calibration](../../src/scara_chess_vision/README.md) · [Arm coordinates](../../src/scara_chess_game/config/arm.yaml) · [Full-game test](../../src/scara_chess_game/test/full_game.py)

```mermaid
flowchart LR
    A[D435 image] --> B[Identify board and check legal move]
    B --> C[Stockfish reply and transfer plan]
    C -->|MOVE| D[STM32 homes, picks, transfers and releases]
    D -->|DONE| E[Jetson verifies the new board]
```

*Figure 2. The arm reports completion before the camera checks Black’s new position.*

The rules adapter rebuilt the game from its UCI move history to retain castling rights, en passant, and turn order. For White’s next move, it generated legal successors and compared each complete piece placement with the camera observation. It accepted a unique match. This also covered moves involving several squares, including castling and en passant. The planner checked the necessary square and tray poses before constructing the transfer list. [Legal-move matching](../../src/scara_chess_rules/include/scara_chess_rules/chess_rules.hpp) · [Transfer planning](../../src/scara_chess_game/src/motion_plan.cpp)

#### December 1 · Tray calibration and controller wiring

**Objective.** Give captures and promotions physical destinations and keep both STM32 targets usable.

**Record.** We captured the 24 tray poses. T1 held Black’s spare queen, T24 held White’s, and T2–T23 took captures and Black pawns removed for promotion. Once Black’s reserve was used, a pawn could represent a queen in the rules while the camera and arm continued to treat it as a physical pawn. Provisional contact depths below Z home were pawn 112, rook 110, knight 107, bishop 96, queen 104, and king 102 mm. Isolated programs exercised an H8–E5 round trip, a tray tour, and a Z-only pawn test configured at 106 mm. [Piece depths and tray map](../../src/scara_chess_game/config/arm.yaml)

After damage to the custom-board MCU, we documented a NUCLEO-G474RE fallback and built separate firmware targets. The PCB harness mapped J0 to PC5, J1 to PC2, and Z to PC3. The wiring handoff covered the stepper buses, magnet MOSFET, displays, CAN transceiver, and switches. Bench display labels and separate probe selection helped identify the intended hardware. [PCB harness](../../mcu_src/chess_game_rbt6/home_switches.h) · [Nucleo target](../../dev_board_src/README.md)

A capture required clearing the captured piece before placing Black’s mover. For capture-promotion with a spare queen, the plan added three transfers in order, clearing the captured piece, disposing of the pawn, and bringing the queen from its reserve. The planner carried a tentative inventory of used slots and reserves with the plan. It validated depths and joint values before sending commands, including checking that the numbers were finite and that the tray had room. [Capture and promotion planner](../../src/scara_chess_game/src/motion_plan.cpp)

#### December 2 morning · Choosing V3 after preprocessing trials

**Objective.** Choose a classifier that recognized our pieces accurately and returned a result quickly enough to check a move.

**Record.** We selected our fully custom V3. In the saved comparison, it achieved **96.88% piece accuracy** and **87.39% piece macro-F1** before the preprocessing update. When we applied the updated preprocessing to V3, the team observed a further improvement in its F1. V6 retained the higher recognition accuracy. V3’s shorter inference time, particularly on CPU, tipped our decision in its favor.

**Table 1. Square recognition and inference time before the preprocessing update.** The benchmark used 209 photographs, with 148 for training, 30 for validation, and 31 for testing. All three recognition metrics use the same 1,984 test squares. Piece accuracy scores the six piece types plus empty. Macro-F1 gives each of those seven classes equal weight. Joint accuracy also requires the correct color on an occupied square.

| Model | Piece accuracy | Piece macro-F1 | Joint accuracy | Mac CPU median / 64 crops | Mac GPU (Metal) median / 64 crops |
| --- | ---: | ---: | ---: | ---: | ---: |
| Custom V3 | 96.88% | 87.39% | 96.72% | 41.59 ms | 16.09 ms |
| V6 hybrid | 99.80% | 99.41% | 99.65% | 193.98 ms | 16.91 ms |

V3 processed the same 64 crops in about one-fifth of V6’s CPU time. The Metal timings were much closer, with a 0.82 ms difference. Each median covers 30 batches after five warmups, from crops already in memory through preprocessing and label decoding. The timer started after camera acquisition, board detection, and cropping. Photos were grouped in chronological blocks of up to five, so a capture session could span splits. [Square-level benchmark data](./evidence/2026-12-02/square-metrics.csv) · [Timing export](./evidence/2026-12-02/inference_timing.csv)

For the integrated game, we kept the D435 RGB stream running between turns to stabilize exposure. We added a live preview, a Button 1 retry that took a fresh image with the arm idle, an encoder-triggered restart, and an archive for observations that needed labeling. The morning revisions also synchronized simulated turns, added USB CAN and PCB flash checks, rotated OLED3 for its mount, and trialed a 1.8° wrist full step. The lighting experiments adjusted contrast per square. The V6 comparison build averaged four quarter-turn views for piece type and used radial brightness and contrast for color. Launcher revision `a437e9c` at 6:35 a.m. and a 6:48 a.m. camera record identify V6 in that integration run. [Launcher](../../run_chess.sh) · [Inference implementation](../../src/scara_chess_vision/scripts/vision_processing.py)

The per-square contrast adjustment used the 3rd and 97th grayscale percentiles to estimate the brightness range. It blended a stretched crop with the original and capped the gain at 2.4. This gave the lighting trials a defined transform that could be applied consistently during evaluation and serving. We observed better V3 F1 after the preprocessing update. The saved table above supplies the earlier benchmark, while the improvement from the later trial is recorded from our team’s observation. [Preprocessing implementation](../../src/scara_chess_vision/scripts/vision_processing.py)

The integrated CAN protocol carried a version, opcode, and 16-bit sequence number. A repeated command with the same sequence and identical bytes received its previous acknowledgement, which avoided starting the physical operation twice when an acknowledgement was lost. DONE carried the original MOVE sequence so the Jetson could associate completion with the right transfer. A one-transfer MOVE fit in 32 bytes, while two transfers fit in a 64-byte CAN-FD frame. [Command handling](../../mcu_src/chess_game_rbt6/Game/game.c)

For camera review, the archive stored the original frame, all 64 color crops, board geometry, predicted placement, available expected placement, and checkpoint hash. The writer completed a temporary archive before renaming it to the final ZIP. Each record started with its labels marked unreviewed, giving us the actual image to check before adding training labels. [Observation archive](../../src/scara_chess_vision/scripts/training_review.py)
