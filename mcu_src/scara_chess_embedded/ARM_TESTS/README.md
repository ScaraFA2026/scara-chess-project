# Mechanical arm progress demo

This branch builds on the passing `PCB_TESTS` hardware interfaces. The demo uses
the two QDD joints, the J2 vertical stepper, the PB12 magnet switch, and the two
buttons. The end-effector rotation motor, Hall homing, AS5048A angle calibration,
Jetson link, OLEDs, and LEDs are not part of this sequence.

## Select and tune

`include/arm_tests.h` contains the numeric test flags:

```c
#define ARM_TEST_MODE 1
#define ARM_PICK_PLACE_TEST 1
```

On this branch ARM mode is the default. `ARM_PICK_PLACE_TEST=0` leaves the arm
idle. Set `ARM_TEST_MODE=0` to run the original flags in
`PCB_TESTS/include/tests.h`; the PCB build script also selects that mode explicitly.
The two test modes cannot be enabled together. The unfinished legacy application
sources remain excluded from both CubeIDE build configurations.

Edit the four global variables at the top of **`src/arm_tests.c`**:

```c
float down_height = 70.0f;
float up_height = 0.0f;
float j0_rev = -0.15f;
float j1_rev = -0.15f;
```

| Variable | Meaning |
| --- | --- |
| `down_height` | Pickup AND placement depth in mm below the manually established top |
| `up_height` | Depth in mm below that top while carrying the piece sideways; 0 is the top |
| `j0_rev` | Signed J0 output revolutions relative to its captured starting position |
| `j1_rev` | Signed J1 output revolutions relative to its captured starting position |

Use `0 <= up_height < down_height`. The values above are the current demo tuning.
Button 1 refuses to start if both heights are zero. A joint may have
zero displacement. J0 and J1 start their moves in the same control-loop pass;
they independently obey the same speed/acceleration limits, so different distances
may finish at different times. The sequence waits for **both** to settle.

The globals are copied when a cycle starts. Debugger edits during a cycle apply
to the next cycle. Revolutions use the controllers' existing output gearing;
no degree conversion or new gearbox calibration is added. The first cycle captures
the QDD starting positions after confirmed STOP replies. Subsequent button cycles
reuse those original positions after returning home, avoiding accumulated drift.

`include/arm_tests.h` also provides the mechanical and motion settings:

- J2: Prusa 1.8-degree Z-axis motor with its original lead screw:
  200 full steps/revolution, 16 microsteps, 8 mm/revolution = **400 STEP pulses/mm**.
  The screw travel matches [Prusa's Z-axis configuration](https://github.com/prusa3d/Prusa-Firmware/blob/MK3/Firmware/variants/MK3S.h),
  which specifies `3200/8` microsteps/mm.
- `ARM_J2_DOWN_DIR_HIGH`: **1 selects DIR HIGH for down and DIR LOW for up**.
  This matches the installed wiring: the initial DIR LOW lowering command moved up.
- J2 uses a 8000 Hz pulse rate, which is **20 mm/s** with these
  mechanics. Move timeouts scale with pulse count; a 70 mm movement takes 3.5 seconds.
- QDD: 0.05 rev/s, 0.10 rev/s², 2 Nm maximum torque, 200 ms controller watchdog.
- Pickup waits 500 ms after magnet ON. Release holds the arm stationary for
  5 seconds after magnet OFF before lifting and returning home.
- Configured bounds are 200 mm depth and ±1 output revolution relative to start.
  These are software bounds, not a measurement of the assembled arm's clearance.

## Run

1. With power/reset handled appropriately for manual positioning, put J2 at the
   intended top. This becomes **height 0 at firmware startup**. Put the chess piece
   directly below the magnet and position J0/J1 at the desired starting pose.
2. Set the four globals and J2 direction, then clean/rebuild and flash the new image.
3. Open the existing ST-LINK serial terminal at **115200 baud, 8N1**. Initialization
   checks J2 configuration and prepares CAN without commanding a motion cycle.
4. Release Button 1 if it was held at reset, then press it to start one cycle.

The sequence is:

1. Confirm STOP on both QDDs, capture their initial output positions, and establish holds.
2. Lower J2 to `down_height`.
3. Turn the magnet ON and wait for pickup.
4. Raise J2 to `up_height`.
5. Move both QDDs to their initial positions plus `j0_rev` and `j1_rev`.
6. After both settle, lower J2 to the same `down_height`.
7. Turn the magnet OFF and hold position for 5 seconds to allow release.
8. Raise the empty end effector to **height 0**, even if `up_height` is nonzero.
9. Return both QDDs to their originally captured positions.
10. Print `ARM COMPLETE` and hold. A fresh Button 1 press starts another cycle.

Button presses during a cycle are not queued. Holding Button 1 does not repeat it.
**Button 2 halts the sequence** and requires a reset/re-established manual zero.
It is a software halt, not a hardware emergency stop. On a halt or motion fault,
the magnet retains its current state so a carried piece is not deliberately
dropped; if it remains ON, support/remove the piece and remove its load power
when appropriate. QDD STOPs are best effort if CAN has failed. A healthy J2 driver
stays enabled to hold the vertical axis; a driver/SPI/readback fault disables it.

## Implementation and wiring

| Function | Hardware |
| --- | --- |
| J0 / J1 | FDCAN1, moteus IDs 1 / 2; existing 1 Mbit/s arbitration, 5 Mbit/s data |
| J2 STEP / DIR / EN / CS | PC0 TIM1_CH1 / PC1 / PA6 active LOW / PC8 |
| Magnet | PB12, active HIGH, existing Adafruit 5648 MOSFET module |
| Start / halt | PB0 / PB1, active LOW with pull-ups |
| Unused EF motor | PB10 enable stays HIGH (disabled) |

`Core/Src/main.c` calls `arm_tests_init()` after peripheral/serial setup and
`arm_tests_run()` on the existing 20 ms deadline. SysTick calls `arm_tests_tick()`
for the J2 pulse deadline. Both QDDs are refreshed while lowering, raising,
waiting for magnet dwell, and holding after completion.

`arm_qdd.c` retains the PCB-tested **mode-first command ordering**, explicit
watchdog/speed/acceleration serialization, NOP CAN-FD padding, complete reply
validation, 100 ms feedback deadlines, and bounded STOP confirmation. It tracks
both motors separately and requires five fresh settled replies per target.

`arm_j2.c` retains the tested TMC2240 configuration, real EN/DIR/configuration
readback, startup GSTAT clear, fault monitoring, and PWM2 falling-edge pulse
counting. Absolute depths are converted to integer pulse coordinates before
subtracting the current position, preventing rounding drift over repeated moves.
J2 remains enabled between moves and on completion. Height is a counted-step
estimate; this demo does not home or detect missed steps.

## Build and checks

From `mcu_src/scara_chess_embedded`:

```sh
python3 ARM_TESTS/build.py
python3 ARM_TESTS/host/check_sequence.py
python3 ARM_TESTS/host/check_qdd.py
python3 ARM_TESTS/host/check_j2.py
```

The build needs Arm GNU tools on PATH, or `--cc /absolute/path/to/arm-none-eabi-gcc`.
It produces `ARM_TESTS/build/arm_tests.elf`, `.hex`, `.bin`, `.map`, and
`build_config.json`. It does not flash. Both CubeIDE Debug and Release include
the new source directory and headers; refresh the project and clean/rebuild.
Existing tracked `Debug/` artifacts are not updated by the standalone build.

Host checks use Clang, AddressSanitizer, and UndefinedBehaviorSanitizer with
simulated hardware. They cover sequence ordering, configuration, debounce,
concurrent QDD packets/replies, return positions, pulse counts/directions, holding,
timeouts, and fault behavior. Negative QDD feedback also exercises the shared
parser fix that assembles 32-bit values with unsigned shifts.

These software checks do not establish actual pickup, travel direction,
clearance, missed-step behavior, or holding under the assembled arm's load.
The owner reports that the original PCB suite passed on hardware and that the
pick-and-place demo worked with the assembled arm on November 3, 2026. Recheck
travel and pickup after changing the tuning or mechanical setup.
