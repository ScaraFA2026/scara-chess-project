# STM32G474RBT6 chess firmware

Build this PCB target from this directory on the Mac. The game image shares the HAL, moteus, OLED and TMC2240 drivers with the existing embedded project.

```sh
python3 build.py --cc /opt/ST/STM32CubeCLT_1.17.0/GNU-tools-for-STM32/bin/arm-none-eabi-gcc
python3 host/check.py
```

The build writes `build/chess_game.hex`, `build/chess_game.bin` and `build/chess_game.elf`. The host checks simulate the game protocol, button and OLED states, both QDD controllers, the physical switches, and the step pulses. Building and testing do not flash the PCB.

## Game controls

Power-up leaves the arm stationary. OLED3 displays the connection or fault status. After the Jetson connects, the controller checks for both QDD100s. The Jetson locates the board and then enables setup. Place the pieces, turn the knob clockwise to increase Stockfish Elo or counterclockwise to decrease it (1350 through 2850 in steps of 50), then briefly press the knob on PB5 to confirm. Press PCB Button 1 (PB0) after each White move or to retry a position mismatch. Hold the knob for 1.2 seconds while the arm is idle to return to new-game setup with the existing board lock. If a starting position or White move is rejected, correct the board and press Button 1 to have the camera check it again.

OLED3 is rotated 180 degrees for the installed mount. It displays TURN, WARNINGS, and MESSAGES during play. Setup shows the Elo and the knob directions and confirmation prompt. The footer shows move number, Elo and White’s material score or the squares where Black pawns represent queens. A missing event ACK appears after two seconds. The PCB retries the event until acknowledged. A fresh connection starts board setup again when the arm is idle. A reported QDD controller fault, a missing drive, or an interrupted physical move remains latched across reconnects. Correct the fault and reset the PCB before starting again.

When Black promotes using the pawn itself, OLED3 lists its verified square beside “Pawn plays queen.” The square follows the piece for the game. When White captures it, the square disappears and OLED3 credits White with a queen.

## PCB home-switch harness

| Logical switch | PCB connector | MCU pin |
| --- | --- | --- |
| Switch 1 / J0 | EF Hall | PC5 |
| Switch 2 / J1 | J2 (Z) Hall (`J2_HALL`) | PC2 |
| Switch 3 / J2 (Z lift) | J1 Hall | PC3 |

Each switch closes to ground and uses an internal pull-up. PA4 is unused for PCB homing. The PCB mapping is defined in [home_switches.h](home_switches.h).

## Motion and communication

The Jetson commands one or two ordered transfers per CAN FD frame on the shared 1 Mbit/s nominal, 5 Mbit/s data bus. The four game identifiers are 0x350–0x353. Moteus feedback uses FIFO0 and game traffic uses FIFO1. Arm movement starts after the move ACK is queued. DONE includes the original move sequence and follows release, Z lift, wrist unwind, joint rehoming and acknowledged QDD stops.

Each pickup and placement uses joint revolutions relative to the two hall switches and lift depth in millimeters downward from Z home. Each placement adds wrist compensation supplied by the Jetson in signed CCW-positive degrees relative to its pickup orientation. The wrist establishes its zero at power-up. J0 is moteus ID 2 and J1 is ID 1. Both stepper drivers use SPI chip identification for initial detection. The wrist and lift use step counting and do not measure shaft following.

Long moves have no elapsed-time limit. The row-sweep driver's individual CAN reply, hall-switch travel and loss-of-drive-command protections still run. A drive fault or a terminal Jetson fault during a move stops the arm, preserves the magnet state and suppresses the completion event. OLED3 retains the fault reason while showing any missing event ACK. The trajectory uses the row-sweep settings of 0.10 output revolutions/s and 0.10 revolutions/s². After gripping, the lift returns to its calibrated zero depth before the joints carry the piece across the board. The board, tray and promotion poses come from the Jetson. Physical play requires verifying clearance with the tallest carried and standing pieces, including transfers to and from the tray.
