# Ian Chan’s Lab Notebook

**ECE 445 · Fall 2026 · Project 8 · Accurate Pick and Place Arm**

**Team** · Ian Chan, Michael Talapin, and Nithin Durgam

**Teaching assistant** · Abdullah Allawad

About 18 seconds into our bench video, the electromagnet lets go of the chess piece. Getting to that release took a breadboard, a reduced harness, and a preset move started from a manual zero. To play a game, the arm still had to find its own reference, reach squares across the board, and recover when a move went wrong.

I designed the controller PCB and handled breadboarding and electrical integration. Nithin and I developed and debugged the firmware together. He led vision and Jetson integration. Michael designed, fabricated, assembled, and integrated the arm.

I assembled this retrospective on December 7, 2026 from project reports, CAD outputs, repository history, and our final-report handoff. The entry dates identify the supporting records or checkpoints. Dated TA meeting notes were unavailable. The October 2 and November 2 entries document my follow-through after Design Review.

## 2026-09-18 · Proposal checkpoint — partitioning the system

A single transfer gave us a concrete design problem. The two planar joints had to bring the magnet over a square, the lift had to lower it onto the piece, and the wrist had to compensate for the change in heading as the arm moved.

**Design decision.** The project split the camera and game workload from the actuator workload. The Jetson Orin Nano would recognize the board and plan transfers. The STM32 would command the drives, read switches and operator inputs, update the displays, and report motion completion and faults. That made it possible for us to exercise actuator commands on the bench while camera integration was still underway.

**Evidence.** Team proposal dated September 18 and the October 2 design document.

## 2026-10-02 · Design Review checkpoint — interfaces and acceptance tests

**My work.** I planned to check the power and GPIO interfaces, then use development-board wiring to exercise each peripheral before moving the interfaces to the custom board. The board design put the three displays on shared SPI clock and data with separate chip selects. The TMC2240 channels could use SPI for configuration while keeping separate STEP, DIR, and enable lines for motion.

![Block diagram of the planned SCARA controller interfaces](figures/controller-interfaces.png)

*Figure 1. Controller interface block diagram from my November 3 progress report, Figure 1. The external joint encoders and LED strip shown here were part of the design and early tests. The December 1 reconstruction entry records which peripherals it carried forward.*

**Acceptance criteria used in later entries.** Horizontal radial error after settling ≤ 3.0 mm. At least 90 successful transfers in 100 attempts. CAN application-message loss ≤ 1%. Joint supervision ≥ 50 Hz. Operator response ≤ 100 ms, with a separate rotary false-count limit of 1%. The rails were specified within ±5% at 24 V/10 A, 5 V/2 A, and 3.3 V/1 A.

**Review follow-through.** After Design Review I turned the dev-board wiring into a routable PCB with a connector map and labeled pin 1. The November 2 entry records the routing changes and the checks I used to decide whether the board was ready for fabrication.

## 2026-10-25 · Component-test checkpoint — breadboard and CAN isolation

**Setup.** I handled the breadboard wiring and worked with Nithin on bring-up using the NUCLEO-G474RE. The setup included shared grounds, CAN wiring to the QDD100 drives, TMC2240 driver headers, three OLEDs, buttons, and a rotary selector. Nithin wrote and recorded the early component tests. The October 25 confirmation excluded Hall sensors and the electromagnet.

| Interface | Test and observed result | What I could infer |
| --- | --- | --- |
| QDD100 CAN FD | Queried IDs, commanded bounded travel, read feedback, and requested STOP. IDs 1 and 2 responded, and both joints moved. | The controller could address the two drives and exercise the command path. |
| TMC2240 | Sent 256 pulses at 500 Hz in each direction. The two channels were checked using one working driver module. | STEP/DIR and enable could be exercised independently. I still needed a simultaneous test with both motors loaded. |
| OLEDs and controls | Wrote a distinct label to each OLED. Held and released buttons, then turned and pressed the selector. The labels and events responded as expected. | Separate selects and the active-low inputs worked in the bench setup. The test gave no latency measurements. |
| Early encoder and LED tests | Both AS5048A channels returned the expected parity error on a deliberately incorrect command. The LED strip followed its color sequence. | The SPI exchange reached both encoders. A separate physical reference was needed to check angle accuracy. |

**CAN debugging.** When the drives responded through the computer CAN adapter but communications through the controller were unreliable, the adapter test narrowed the search to the controller path. A transceiver mode connection was corrected during bring-up. Nithin and I also worked on command serialization, reply matching, and timing. The records do not tie each symptom to a specific change.

**Evidence.** October 25 confirmation preserved in the November 3 handoff, my progress report §3.1, and [Nithin’s project notebook](../nithin/nithin.md).

## 2026-10-29 · Firmware commits — a repeatable arm test

Once we could command each interface separately, I wanted a way to start the same arm test with a button and see what happened in the serial/CAN console. I integrated the PCB build profile, added that test, and added support for the Mac mjbots CAN FD adapter. Nithin and I shared the firmware work. The button path gave us a repeatable starting point while camera integration continued.

**Build observations.** The Nucleo used the G474RE target. The custom G474RB build used a 128 KiB flash map and an external 8 MHz clock. My November 3 report recorded a 109,916-byte debug image and a 64,724-byte release image. The release image left 131,072 − 64,724 = 66,348 bytes in flash. Both images linked. A standalone boot check still needed a power cycle with the debugger disconnected.

**Code evidence.** The [PCB-profile commit][pcb-profile] selects the board-specific build, the [arm-test commit][arm-test] adds the button and console path, and the [adapter commit][adapter] adds a second way to reach the CAN bus. The links identify the historical test implementation. The integrated game protocol is documented in the December entries.

## 2026-11-02 · PCB C.2 review — power, CAN, and fabrication checks

**My work.** I drew the STM32G474RBT6 schematic, routed the four-layer PCB, and prepared the fabrication output. On the breadboard, jumpers made it easy to change a connection. For the PCB, I gave each cable a labeled connector and used a pin map so connector orientation could be checked from the board and harness sides.

![KiCad component-side render of the routed C.2 controller board](figures/controller-c2-kicad.png)

*Figure 2. C.2 controller PCB render from my November 3 progress report, Figure 2. The three OLED headers run along the top edge, and the shared CAN headers sit on the right.*

**Power decision.** I kept 24 V and the high-current motor and coil returns on external distribution. The external 24 V rail fed the QDD100 drives, the stepper motor supplies, and the buck converters. Regulated 3.3 V entered the controller at J101 and regulated 5 V entered at J102. Logic and loads shared a ground reference. J801 carried the magnet command and signal ground to the external MOSFET module, whose load supply and return went to the external distribution.

![KiCad view of J101, J102, and the planned LED strip power connectors](figures/controller-power-connectors.png)

*Figure 3. C.2 power connectors from my November 3 progress report, Figure 4. J101 and J102 are the regulated inputs. J702 and J703 were provided for the planned strip feed.*

**CAN decision.** I used an MCP2558FD with 3.3 V VIO and 5 V VDD. J201 and J202 share CANH and CANL. JP201 connects the 120 Ω termination when the PCB is at an end of the bus. With two 120 Ω terminators and power off, the expected bus resistance is [1/(120 Ω) + 1/(120 Ω)]⁻¹ = 60 Ω. This was a meter check to perform during wiring.

![KiCad motion-sheet schematic showing U201, D201, JP201, R202, and the two CAN connectors](figures/can-fd-schematic.png)

*Figure 4. C.2 CAN FD circuit from my November 3 progress report, Figure 3. U201 translates the STM32 signals, D201 provides bus protection, and JP201 switches R202 across the pair.*

**Layout iterations.**

| First review | Change I made | Readback |
| --- | --- | --- |
| First refill left PB8/BOOT0 open to R4 | Shifted a ground via about 0.25 mm and routed the connection | No opens in the rechecked design |
| SPI3 clock reached the source resistor after 78.37 mm and four vias | Moved R401 closer to the MCU | 8.08 mm and two vias before R401 |
| An open through-via intersected the reset capacitor land | Moved the via out of the pad to reduce the risk of solder draw | Geometry review found no through-via drills intersecting front SMD lands |
| Screen select and SPI3 data ran in parallel with 0.20 mm spacing | Separated the parallel routes | 1.20 mm over the 45.85 mm reviewed run |

**Calculation.** For the planned 5 V strip feed, I estimated PCB copper drop with `R = ρ(L_feed + L_return)/(w·t)`, where copper resistivity `ρ = 1.68 × 10⁻⁸ Ω·m`, combined trace length `L_feed + L_return = 66 mm`, width `w = 6 mm`, and thickness `t = 35 µm`. This gives `R ≈ 5.28 mΩ`. At the 5.4 A planning allowance, `ΔV = IR ≈ 28.5 mV`. The estimate covers the copper paths. The harness, terminals, and buck would need loaded measurements.

**Verification.** The reviewed KiCad outputs had zero ERC or DRC violations, opens, or schematic-to-board mismatches. Reconstructed export connectivity matched 317 of 317 electrical pads, and the connector check matched 138 of 138 contacts. I still wanted to meter the physical harnesses and probe SPI3 at the farthest receiver with all branches attached.

**Evidence.** C.2 board review, fabrication readback, and my November 3 progress report §§2–3.2.

## 2026-11-03 · Progress report checkpoint — preset pick and place

**Setup and objective.** Michael assembled the arm. Nithin and I used the Nucleo and a reduced harness for a preset move so we could focus on pickup and release. We started from a manual zero and commanded 70 mm of vertical travel and −0.15 output revolutions on each planar joint.

The video shows the piece in transit at about 14 s. Tape on the metal pickup face helped it release at about 18 s. By about 30 s the arm was back over the bench. That run gave us a working preset move. The next challenge was to start from a repeatable home reference and reach a square picked by the game.

![Two bench video frames showing the chess piece in transit and being released](figures/preset-transfer-frames.png)

*Figure 5. Team bench demo, from Figure 5 of my individual progress report. The frames came from Nithin’s IMG_2350.mov demo record.*

## 2026-11-05 · Wiring handoff checkpoint — taking the PCB to the bench

**Objective.** Make the C.2 wiring and firmware setup reproducible for integration. The partner handoff collected the board outputs, connector definitions, and notes for selecting the PCB target.

**Decision and follow-up.** Pin 1 can look reversed when a plug is viewed from its wire side. I planned to meter a harness end to end against the connector map before plugging it in. My first-power plan started with the loads unplugged and current-limited logic power, followed by SWD programming, a standalone power cycle, and one peripheral path at a time. I planned to check CAN termination with power off and watch the switch diagnostics before allowing automatic homing.

**Evidence.** November 5 partner handoff and the assembly/bring-up plan in my progress report §3.3.

## 2026-11-24 · Calibration dataset — storing poses relative to home

The preset move started at a manual zero. For a game we needed a reference the arm could find again. The team recorded the first complete 64-square calibration dataset. Nithin and I worked on the embedded motion that uses those targets.

**Calculation.** For each joint, `stored offset = mean joint position at the square − mean startup joint position`. At run time, `commanded position = fresh home position + stored offset`. Each term uses joint output revolutions and the same sign convention. The home-relative table can account for the changed reference after a fresh home. A board rotation still requires poses for the new board geometry.

**Follow-up.** Check near, central, and far squares after rehoming and record which table was active. The checkpoint establishes the dataset date. Individual measurements and collection roles are incomplete in the available record.

## 2026-11-29 · Integration checkpoint — measuring return at the pickup point

**Setup.** The team’s physical pick-and-place and return-position checks were documented in the November 29 handoff. The dial indicator was mounted on a separate adjustable stand. Its tip measured at the electromagnet, where positioning error affects pickup.

**Reported observation.** The worst observed return deviation was within 3 mm over approximately 100 trials. The record available to me has no individual readings, measurement directions, uncertainty, or per-square coverage. A single indicator direction is evidence for return repeatability along that direction. Checking the 3.0 mm radial requirement across the board would require settled offsets `Δx` and `Δy` relative to each target center and `r = √(Δx² + Δy²)` in millimeters.

![Dial gauge on a separate stand beside the arm, with its probe pointing toward the pickup point](figures/dial-gauge-setup.png)

*Figure 6. The team’s return-position setup, reproduced from Figure 5 of the final report. The dial gauge reads displacement along the probe axis.*

**Evidence.** November 29 presentation handoff and final report §3.1.

## 2026-11-30 · Rotated-board dataset — placement lookup follow-up

The rotated board got its own calibration dataset. In the integrated tests I traced unsuccessful placements to the lookup table and rehomed the affected part of the arm. The useful question for the next run was whether the same square still missed after rehoming. The affected square IDs and a post-correction success count are missing from the test summary.

**Follow-up.** Repeat the same failed source and destination pairs after rehome. Log the table version, physical board orientation, requested joint offsets, and resulting square so a bad pose entry can be traced separately from a home reference problem.

## 2026-12-01 · Nucleo replacement and capture-tray checkpoint

**Setup decision.** After the custom controller MCU was damaged, the team prepared a NUCLEO-G474RE replacement so the game could keep using the shared embedded application. The replacement uses an external MCP2562FD and the Nucleo-specific USB/external supply wiring. It retains actuator feedback and mechanical home switches. The external AS5048A encoders were dropped because of implementation complexity, and the replacement omitted the NeoPixel strip.

| Home input | C.2 PCB firmware | Nucleo firmware |
| --- | --- | --- |
| J0 / base | PC5, EF Hall connector | PA4 |
| J1 / elbow | PC2, J2 Hall connector | PC3 |
| Z / lift | PC3, J1 Hall connector | PC2 |

The switch wiring is normally open and closes to ground. The PCB names in the table refer to historical Hall labels. The specific target and harness matter because the same physical axis goes to different pins on the two builds.

**Result and follow-up.** Capture-tray poses were added to the calibration on December 1. Before using them in play, I would identify which firmware was flashed, confirm the three switch bits and directions by hand, and check loaded clearance both to and from the tray. [PCB harness mapping](../../mcu_src/chess_game_rbt6/README.md#pcb-home-switch-harness) · [Nucleo wiring and build](../../dev_board_src/README.md#wiring-assumptions) · [PCB mapping commit][home-map]

## 2026-12-02 · Integrated firmware checkpoint — transfer sequence and Z debugging

Nithin and I worked on QDD command and feedback handling, STOP behavior, STEP/DIR control, homing, transfer sequencing, and the Jetson status exchange. The integrated game uses CAN FD at 1 Mbit/s nominal and 5 Mbit/s data, with game message IDs `0x350`–`0x353`. J0/base is moteus ID 2 and J1/elbow is ID 1. An accepted command is acknowledged before motion starts. The DONE event is associated with the original sequence and follows the return and QDD STOP confirmation. OLED3 shows the game or fault state.

~~~text
Accepted move → home Z and planar joints → approach → lower Z → energize magnet → lift
              → planar transit with wrist compensation → lower Z
              → release → rehome Z → return and unwind wrist → rehome planar joints → confirm STOP → DONE
~~~

*Figure 7. Simplified transfer flow based on the shared game and motion code. Fault handling can terminate the move and suppress DONE.*

**Command calculations.** The lift uses 200 full steps/rev, 16 microsteps/full step, and an 8 mm/rev screw lead. The conversion is `(200 × 16)/8 = 400 pulses/mm`. At 8,000 pulses/s the commanded lift speed is `8,000/400 = 20 mm/s`. Those commands provide pulse counts and rates. Loaded displacement and missed steps require a physical measurement.

With a common positive rotation convention, the tool angle change in the world frame is `Δθ_world = ΔJ0 + ΔJ1 + Δθ_wrist`. Holding the tool angle fixed gives `Δθ_wrist = −(ΔJ0 + ΔJ1)`, with all angles in the same units. The game firmware receives signed wrist compensation from the Jetson in degrees. Grip slip and motor following affect physical orientation.

| Observation | Debugging and change | Verification boundary |
| --- | --- | --- |
| The arm reached approach, but Z did not lower and the magnet stayed off. | Diagnostics showed the PWM channel stayed BUSY after pulses stopped. We changed the stop path to `HAL_TIM_PWM_Stop` so subsequent bursts could start. | The shared host simulation models BUSY and the stop transition. Repeated-burst coverage checks the state transition without a physical lift. |
| Z sometimes stopped before it reached the home switch. | A brief LOW paused pulses. The shared logic now accepts contact only after 20 ms continuously LOW. A rejected transition lets the seek resume within the original 10 s deadline. | The logic rejects brief LOW transitions. The record leaves their electrical cause open. |

**Code evidence.** [Axis control](../../mcu_src/chess_game_rbt6/Game/axes.c) contains the PWM stop and Z contact logic. [Motion configuration](../../mcu_src/chess_game_rbt6/Game/motion_config.h) defines the timing and lift constants. [Motion implementation](../../mcu_src/chess_game_rbt6/Game/motion.c) sequences pickup and placement, [game code](../../mcu_src/chess_game_rbt6/Game/game.c) controls the game exchange, and the [host runner](../../mcu_src/chess_game_rbt6/host/check.py) exercises the C application with simulated hardware.

## 2026-12-07 · Final-report checkpoint — electrical and integrated results

These are team-reported observations consolidated during final-report preparation. The reporting date is December 7. Exact bench dates, controller images, and raw records are incomplete for these runs.

| Test | Recorded result | Interpretation |
| --- | --- | --- |
| Supply regulation | Oscilloscope readings within ±1% of nominal under load | Inside the ±5% voltage band. The actual load currents, sweep points, duration, ripple traces, and temperatures are unavailable, so qualification at 10 A / 2 A / 1 A remains open. |
| CAN communication | Zero observed message errors in one game | Evidence the bus operated during play. Frame count and error counters are unavailable for checking the ≤1% application-message loss requirement. |
| Operator inputs | 3 missed detections in 100 trials. Detection was `(100 − 3)/100 = 97%`. | The aggregate measures detections. The ≤100 ms response and rotary ≤1% false-count requirements each need their own observations. |
| Integrated placement | 97 successes in 100 attempts | Exceeded the 90/100 target by seven transfers. The test covered all six piece types, both colors, and near, central, and far board positions. |
| Z transport clearance | 10 mm reported | The piece pair, measurement method, and path coverage were unavailable. |
| Loop timing | 500 iterations timed with printed start and end timestamps | 50 Hz allows `1/50 s = 20 ms` between completed updates. The maximum completed-update interval and treatment of blocking time are unavailable. |
| Magnet switching | Pickup and release demonstrated in team tests | No dedicated coil-current, switching-spike, temperature, or 50-cycle characterization was recorded. |
| Joint sensing | Independent AS5048A encoders omitted | The independent ±0.05° sensing target was left unverified. |
| Vision integration, led by Nithin | 96.31% recall and 95.2% F1 reported after V3 retraining on the camera-capture evaluation | Reported recall exceeded the 90% target. This was Nithin’s evaluation. |

![Bar chart of the integrated test showing 97 correct placements and 3 unsuccessful placements](figures/integrated-transfer-results.png)

*Figure 8. Aggregate counts from the team’s final report, Figure 7. The vertical axis counts placements. Each attempt included pickup, transit without a drop or a disturbed neighbor, and upright release in the intended square without intervention. The lookup-table recovery has no separate success count.*

The final report also records passing host checks for acknowledgments, step interrupts, pickup, release, return to home, and device faults on both controller configurations. Those checks let us exercise the sequence and fault paths in software alongside the physical transfer results.

The bench demo recorded one release. The integrated run recorded 97 complete transfers under a definition that included pickup, transit, and upright placement. The three failures are where I would start a rerun. For each attempt I would record the source and destination squares, table version, home status, and the stage where the move failed. For the electrical checks I would log the controller target, firmware commit, loaded rail currents and probe points, and CAN frame counts. For the controls I would record raw edges and accepted events so I could measure latency and separate missed inputs from rotary false counts.

## Source record and acknowledgments

- Team proposal (September 18), design document (October 2), C.2 board and fabrication review (November 1–2), my individual progress report (November 3), partner wiring handoff (November 5), presentation handoff (November 29), Nucleo wiring handoff (December 1), and the team final report and final-report context (December 7).
- Figures 1–5 come from my November 3 progress report. Figure 5 uses Nithin’s demo frames. Figures 6 and 8 reproduce team final-report figures, and Figure 7 summarizes the shared repository implementation.
- I used Codex to help assemble these retrospective entries from project evidence. The October `codex/ians-codex-code` work included AI-assisted development. The code links identify recorded changes, and the notebook credits shared firmware work to Nithin and me.

[pcb-profile]: https://github.com/ScaraFA2026/scara-chess-project/commit/a01c9f9e294dec293ae0ad1dc463dc007a6aa5c3
[arm-test]: https://github.com/ScaraFA2026/scara-chess-project/commit/12f5ce80eeb6ed6eecaec593718c7800f85089ca
[adapter]: https://github.com/ScaraFA2026/scara-chess-project/commit/10fff7888b2737587000896103280a1e12f5a569
[home-map]: https://github.com/ScaraFA2026/scara-chess-project/commit/adb0f8f97a55a94dbd5c01b86464b04e9b69b8e8
