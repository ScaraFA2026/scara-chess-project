# Final report handoff

Prepared December 9, 2026 for the teammate continuing Team 8’s ECE 445 final report.

## Start here

Edit [ECE445_Final_Report.docx](ECE445_Final_Report.docx). The matching [PDF](ECE445_Final_Report.pdf) is the last checked export, dated December 9. It has **12 pages of main text** and **26 physical pages total**, including front matter, references and the complete A3 schematic appendix. The latest revision follows the supplied **20-page body limit**, excluding references and appendices. Keep that body limit and update the contents, captions and cross-references after editing.

Use the first-person team voice, quantitative results and IEEE citations. Read the [final report guidelines](reference/ECE_445_Final_Report_Guidelines.pdf) before final export. Grading references are the [technical rubric](https://courses.grainger.illinois.edu/ece445/documents/grading_rubrics/FR_evalsheet2.pdf) and [formatting checklist](https://courses.grainger.illinois.edu/ece445/documents/grading_rubrics/FR_evalsheet_english.pdf).

## Included files

- Current editable DOCX and matching PDF.
- [Live recall graph](Live_Recall.png), also embedded in the report.
- [Design document](reference/design_document_445_fa26.pdf), containing original requirements, budget and weekly plan.
- [Proposal](reference/project_proposal_ece445_fa26.pdf).
- [PCB schematics](reference/PCB_schematics.pdf) and [wiring guide](reference/PCB_wiring.txt).
- Course report guidelines.

The DOCX embeds the dial-gauge photograph, CAD images, diagrams and placement chart.

## Team ownership

Project — Accurate Pick and Place Arm, Project 8, Fall 2026
TA — Abdullah Allawad

- **Ian Chan** handled PCB, breadboarding and electrical integration, and made major firmware contributions.
- **Michael Talapin** handled all mechanical work.
- **Nithin Durgam** handled vision, Jetson integration and firmware.
- **Ian and Nithin shared firmware development.** Firmware logs in Nithin’s project records also represent substantial work by Ian.

The report’s weekly table adapts the design document’s original plan to this clarified ownership. The dates are planned dates. Recorded completion milestones include square calibration November 24, rotated-board calibration November 30, tray calibration December 1 and the model benchmark December 2.

## Owner-confirmed results

| Topic | Result and method |
| --- | --- |
| Physical transfers | 97 successes in 100 attempts. All six types, both colors and near/central/far locations. Success required correct pickup, no drop or disturbed neighbor, and upright release in the intended square without manual help. |
| Placement failures | Traced to lookup-table positions. The affected part was rehomed. Exact faulty entries and post-recovery tally are unavailable. |
| Positioning | About 100 dial-gauge trials at the end-effector electromagnet. Largest reported return deviation within 3 mm. Photo embedded. Raw readings, probe directions, target coverage and uncertainty are unavailable. |
| Z clearance | 10 mm reported. Piece heights, payload and path coverage for this measurement were not supplied. |
| Timing | 500 main-loop trials using printed start/end timestamps. Maximum interval between completed updates remains unavailable. |
| Power | Oscilloscope measurements under load showed rails within ±1%. Test currents, load sweep and thermal results were not supplied. |
| CAN | Zero observed message errors over one game. Frame count and game duration were not supplied. |
| Inputs | Three missed detections in 100 combined button/rotary trials, giving 97% detection. Latency and rotary false counts were not separately measured. |
| Magnet driver | No dedicated electrical characterization. Integrated transfers exercised pickup/release. |
| External AS5048A encoders | Omitted for complexity. Actuator feedback and mechanical switches remained. |

Configured values are distinct from measurements. The loop requirement is **at least 50 Hz**, or at most **20 ms between completed updates**. The 3 mm requirement is radial error relative to a target. A dial gauge along one direction establishes the corresponding displacement/repeatability.

## Vision results and evaluation

Nithin’s preprocessing locks board geometry, projects the piece-top plane, warps to 768 × 768 and divides it into 64 crops of 96 × 96. Crops become grayscale inputs in [0, 1]. The model predicts piece type/empty and color.

V1 used shallow max/average-pooling branches. V2 added depth. V3 added a 128-unit nonlinear fusion layer. V4 added a seven-unit hidden layer. V5 used YOLOv8n classification trained from scratch on project crops. V6 composed the trained V5 piece branch and V3 color branch without extra composition training. YOLO was the open-source classification benchmark.

The owner selected **V3** for its speed and accuracy tradeoff.

- Archived 31-image benchmark, 1,984 squares including 384 occupied pieces. V3 all-square accuracy **96.72%**, occupied-piece recall **84.38%**, piece-class macro-F1 **87.39%**. V6 all-square accuracy **99.65%** and occupied recall **98.70%**.
- Mac CPU median per 64-square batch was **41.59 ms for V3** and **193.98 ms for V6**, including preprocessing and decoding. Camera capture and localization were outside the interval. These are benchmark-machine timings.
- Earlier and retrained V3 evaluated on the same 26 held-out photos correctly identified **149/239 versus 207/239** occupied pieces. Recall improved **62.34% to 86.61%**. Piece-class macro-F1 improved **59.53% to 82.92%**. Training changes included more photos, class balancing and realistic sticker backgrounds.
- Owner separately reported **96.31% recall and 95.2% F1 across 1,000 live-camera trials**. The Jetson stored captures/crops and metadata in ZIPs, then transferred them for model replay. Ground-truth labels were assigned **by hand**, and predictions compared with those labels. HLR-2 requires correct type, color and square.
- The graph displays **100 images**. Their exact selection relationship to the 1,000 trials is unavailable.
- The graph originally said “simulated.” The owner explained that inputs came from real camera feedback and requested correcting the label. The included graph reflects that clarification.
- Precision implied by F1 = 2PR/(P + R) is **94.12%**, assuming F1 and recall describe the same pooled predictions. Raw TP/FP/FN counts and averaging convention were not supplied.

Keep the archived and separately reported live-camera evaluations identifiable. The repository’s launcher references V6 exports, while the report records the owner’s V3 selection. Confirm the final deployed checkpoint before specifying its filename or hash.

## Electrical architecture and implementation references

The 24 V motor rail runs **outside the PCB**. External buck converters feed 3.3 V at J101 and 5 V at J102. Grounds are common and motor-current returns go to external distribution. The original controller uses STM32G474RBT6 and MCP2558FD. A NUCLEO-G474RE replacement with MCP2562FD was prepared after the custom MCU was damaged.

Useful existing repository files.

- [PCB firmware README](../../mcu_src/chess_game_rbt6/README.md) and [motion implementation](../../mcu_src/chess_game_rbt6/Game/motion.c).
- [Game implementation](../../mcu_src/chess_game_rbt6/Game/game.c) and [host checks](../../mcu_src/chess_game_rbt6/host/check.py).
- [Nucleo firmware README](../../dev_board_src/README.md).
- [Vision README](../../src/scara_chess_vision/README.md), including capture-review ZIP contents.
- [Arm configuration](../../src/scara_chess_game/config/arm.yaml), including calibration and contact depths.

PCB and Nucleo home-switch mappings differ. CAN uses 1 Mbit/s arbitration and 5 Mbit/s data. Planar drives are J0 at ID 2 and J1 at ID 1. Present game IDs are 0x350–0x353. Older branches have different protocols.

## Budget and remaining work

Estimated labor is **15 hours/week/member**. The report assumes October 1 through December 2, nine weeks, giving **135 hours each** and **405 team hours**. At $20/h with the course’s 2.5 multiplier, labor is **$20,250.00**. The revised final-build BOM has a **$1,139.11 priced subtotal**, with missing prices explicitly marked. Labor plus priced hardware is **$21,389.11**, with the unpriced components still to be added. The original $1,588.58 hardware budget described an earlier configuration.

The most valuable remaining additions are the maximum update interval, complete dial-gauge protocol, vision counts/averaging, and explanations of missed inputs. Magnet electrical testing and independent output-angle verification were not completed.

See [REVISION_NOTES.md](REVISION_NOTES.md) for the rubric changes and remaining measurements/prices. The portable builder, simulation and diagram sources are in [source](source/README.md). Export the edited DOCX to PDF, check each page and update the contents and captions.
