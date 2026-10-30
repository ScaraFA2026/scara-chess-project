# PCB test implementation notes

Host tests and compilation do not prove wiring. On 25 October 2026, the project
owner reported successful individual and comprehensive testing of the available
components, excluding digital Hall sensors and the electromagnet. Digital Hall
sensors were unavailable. The buck converter was separately reported tested.

The current PCB handoff is in pcb_handoff/SCARA_PCB_Designer_Handoff.docx, with
matching LLM context in pcb_handoff/SCARA_PCB_LLM_Context.txt. It records the
selected STM32G473RET6 and remaining hardware decisions. The firmware and .ioc
still target STM32G474RET6; migration has not been performed. A local ST CubeMX
database comparison verified matching names at all 64 physical package pins and
G473 support for all 44 assigned physical-pin signals.

## Software verification completed

The initial sprint's four complete Arm GNU compile/link builds produced ELF, HEX
and BIN artifacts (sizes before the QDD packet correction below):

| Build | Text bytes | Data bytes | BSS bytes |
| --- | ---: | ---: | ---: |
| Default LED test | 24,108 | 172 | 3,868 |
| Comprehensive | 47,336 | 308 | 12,148 |
| Blocking QDD only | 27,484 | 168 | 3,816 |
| Deferred EF stepper + MOSFET | 27,024 | 172 | 4,484 |

New PCB test sources pass -Wall -Wextra -Werror on the ARM compiler. Existing
moteus diagnostic-parser code emits a signed/unsigned comparison warning in the
full build; that unrelated code is unchanged. CubeIDE Debug/Release include paths
and the .ioc pin inventory were checked, but the CubeIDE GUI build was not run.
PB10 was added for STEP_EF_EN during the test sprint. PC5 was subsequently added
for EF_HALL; a property-by-property CubeMX comparison confirmed that this addition
preserved every existing pin assignment and setting.

Host simulations used AddressSanitizer and UndefinedBehaviorSanitizer for input
debounce/decoding, AS5048A protocol/fault cases, both QDD sequence modes, actual
QDD limit bytes, TMC register/cache sequencing and counted pulses, magnet deadline,
OLED partial transfers and NeoPixel encoding/scheduling. These harnesses ran
locally with mocked hardware. They are not oscilloscope measurements or motor
bench results. Details and limits of each check appear below.

## Selection and expected results

Edit the 0/1 flags in include/tests.h. Keep PCB_TEST_MODE=1. The checked-in
default enables only LED_COMPONENT_TEST; pulling this branch does not enable
motor or magnet actuation. Disable LED_COMPONENT_TEST when testing another
component alone. These use #if, so setting a flag to 0 actually disables it.

| Feature / flag | What it tests | Expected output / observation |
| --- | --- | --- |
| BUTTON_COMPONENT_TEST | PB0/PB1 active-low inputs, 20 ms debounce, rising press events in logical pressed state | Exactly one "Button 1 Pressed" or "Button 2 Pressed" per press; holding does not repeat; release is silent |
| OLED_COMPONENT_TEST | Shared SPI3, reset/DC, three independent chip selects, drawing | Screen 1, Screen 2, Screen 3 on the corresponding displays; a serial labels-sent message |
| LED_COMPONENT_TEST | PA1/TIM2_CH2 DMA, full 90-pixel RGB strip | All pixels cycle RED, GREEN, BLUE, WHITE, OFF once per second; serial LED color messages |
| ROTARY_COMPONENT_TEST | PB6/PB7 quadrature and PB5 push switch | CW/CCW and signed count changes, approximately one count per detent; one "Rotary Button Pressed" per press |
| AS5048A_COMPONENT_TEST | Two SPI2 devices on PC6/PC7 without requiring magnets | Each encoder prints "SPI PASS" and stored zero-register values; parity challenge/clear must succeed |
| HALL_COMPONENT_TEST | PA4/PC3/PC2 digital Hall inputs and debounce | J0/J1/J2 initial state, then MAGNET DETECTED / RELEASED as a magnet is applied/removed |
| QDD_COMPONENT_TEST | CAN IDs 1/2, stop acknowledgment, bounded movement and feedback | -1,+1,0 targets and feedback for each motor, reached messages, then both stopped/PASS |
| QDD_BLOCKING_TEST | Same QDD sequence with a bounded blocking reply wait | Same physical/output sequence; main-loop calls can block up to 100 ms; incompatible with comprehensive mode |
| STEPPER_J2_COMPONENT_TEST | PC8 SPI CS, PA6 EN, PC1 DIR, PC0 STEP | SPI PASS, 256 pulses at 500 Hz forward then reverse, driver disabled; observe motor rotation |
| STEPPER_EF_COMPONENT_TEST | PA15 SPI CS, PB10 EN, PB2 DIR, PA7 STEP | Same stepper sequence on the rotation channel; opt-in even in comprehensive mode |
| MAGNET_COMPONENT_TEST | PB12 control of Adafruit 5648 | Continuous ON after one second for pickup testing; remove load power to stop; opt-in |
| COMPREHENSIVE_TEST | Shared-bus/interrupt operation and combined UI | Individual messages plus button toggles/LED color on all OLEDs and loop-duration statistics |

Buttons, OLED labels and NeoPixel tests were implemented earlier in this sprint.
The overnight work adds the remaining tests, shared status display and build/report
support. Individual tests are selected by rebuilding; the firmware does not
automatically step through operator-driven tests before entering comprehensive mode.

## Build and flash workflow

The project is configured for this PCB sprint in both CubeIDE Debug and Release.
Import/refresh the project and **clean/rebuild** after pulling; do not flash an old
tracked Debug binary. New include paths and PCB_TESTS/src are included. Four robot
application sources are excluded because they contain unrelated errors or rely on
the unfinished application. To return to application work later, restore those
source inclusions and resolve the existing application errors before setting
PCB_TEST_MODE=0.

A reproducible command-line build is also available from the embedded project root:

```sh
python3 PCB_TESTS/build.py
python3 PCB_TESTS/build.py --define LED_COMPONENT_TEST=0 --define BUTTON_COMPONENT_TEST=1
python3 PCB_TESTS/build.py --define COMPREHENSIVE_TEST=1 --output PCB_TESTS/build-comprehensive
```

Arm GNU tools must be on PATH, or supply --cc with the full path to
arm-none-eabi-gcc (arm-none-eabi-gcc.exe on Windows). Python 3 uses only its standard
library. The script produces pcb_tests.elf, .hex, .bin, .map and build_config.json
in the selected output directory. Flash the ELF/HEX with STM32CubeProgrammer or
your normal ST-LINK workflow. It does not flash hardware automatically.
Open the ST-LINK virtual COM port at **115200 baud, 8 data bits, no parity, 1 stop
bit, no flow control**. All printf output uses that computer terminal.

The standalone build intentionally excludes end_effector.c, scara.c, scara_fsm.c
and qdd_joint.c. It reuses the startup, linker script, HAL, BSP and existing drivers.
Build outputs are ignored under PCB_TESTS/build*. Nothing in generated Debug
makefiles or binaries is rewritten or committed.

## Changes outside PCB_TESTS

Paths below are relative to mcu_src/scara_chess_embedded. This inventory covers
the entire sprint since cd00f27, including the earlier OLED and NeoPixel work.

| Path | Change and reason |
| --- | --- |
| .cproject | Include PCB tests and added driver headers in Debug/Release; complete missing Release driver paths; exclude the four robot application source files from this test build |
| Core/Inc/main.h | Add STEP_EF_EN definitions for PB10 and EF_HALL definitions for PC5 |
| Core/Inc/stm32g4xx_it.h | Declare the NeoPixel DMA1 channel 2 IRQ handler (earlier LED feature) |
| Core/Src/main.c | Select PCB startup/main-loop hook; establish 20 ms loop deadline; initialize LED timer/DMA; allocate one extended CAN filter; correct Hall inputs and DIR_J2 output; initialize both stepper enables disabled and configure PB10; initialize PC5 as a Hall input with pull-up |
| Core/Src/stm32g4xx_hal_msp.c | NeoPixel DMA linking/setup; PB6/PB7 pull-ups; CAN interrupt priority for coexistence with the LED refill deadline |
| Core/Src/stm32g4xx_it.c | NeoPixel DMA IRQ routing and 1 ms pcb_tests_tick hook |
| Core/Src/qdd_joint.c | Guard the original CAN RX callback with !PCB_TEST_MODE to avoid a duplicate callback when using the test receiver |
| Core/Src/tmc2240_port.c | Guard the original single-driver transport with !PCB_TEST_MODE; test transport handles two chip selects and bounded failures |
| Drivers/tmc2240_stm32/Inc/TMC2240.h | Increase the existing register-cache instance count from one to two |
| scara_chess_embedded.ioc | Persist LED timer/DMA settings, encoder/Hall input pulls and modes, DIR_J2 output, CAN filter count/IRQ priorities, PA6 disabled initial level, new PB10 enable and PC5 Hall input |
| Drivers/as5048a_stm32/* | New adapted C AS5048A transport, license and provenance |
| Drivers/neopixel_stm32/* | Earlier imported/adapted RGB PWM/DMA transport, license and provenance |

PB10 and PC5 were newly assigned. Existing pin identities were retained. The Hall and
J2 direction changes correct electrical modes on their existing assigned pins.
The LED DMA interrupt now has priority 0 and CAN priority 1; timer pulse-count
interrupts use priority 2 in PCB_TESTS. The short SysTick hook retains priority 0.
This lets the approximately 30 microsecond LED refill deadline preempt CAN parsing.
Scope verification under combined activity is still required.

## Driver additions and reuse

- Added **Drivers/as5048a_stm32**, adapted from vmmaniar/bldc-foc-driver,
  revision 48cbc0da025a9990ee9b18acea2eb5527d16b9fe, MIT. Its README describes the
  HAL transport and parity fixes.
- Earlier in this sprint, added **Drivers/neopixel_stm32**, from
  Crazy-Geeks/STM32-ARGB-DMA revision a47062d56d2855750382ebedf017d0f58135fedd,
  MIT, adapted for 90 RGB pixels and this timer/DMA.
- Reused existing **oled/U8g2**, **moteus_stm32**, and **tmc2240_stm32**.
  No new driver library was needed for buttons, rotary contacts, digital Hall
  inputs or the MOSFET control output.
- Existing application disagreements are described in the QDD and stepper
  sections. Their alternative test behavior stays inside PCB_TESTS.

## What remains unverified or deferred

No requested software component is left unimplemented for lack of another answer.
The missing second NEMA 14 and electromagnet have selectable tests ready for later.
The exact electromagnet voltage/current/duty rating and the motor's rated phase
current/step angle still need hardware confirmation. Neither guessed shaft
distance nor a verified magnet energizing rating is claimed.

The owner's later bench results supersede the original all-pending status.
Unverified items still include encoder angle accuracy/magnet alignment, final
arm calibration, rated-load stepper current/thermal behavior, measured LED/CAN
signal integrity, digital Hall hardware and package pin order, the electromagnet,
and final-PCB power/ground/noise margins. Homing, Jetson
communication, chess logic, emergency-stop architecture and pick-and-place are
outside this sprint. These bench tests do not establish PCB readiness by themselves.

## Waveform checks to perform on the bench

Software checks verify encoding and simulated scheduling, not measured voltages,
rise/fall times, ringing, pulse integrity, CAN termination or real interrupt latency.
Use a scope for electrical levels/edges and a logic analyzer for protocol/counts.

| Signal | Probe / expected measurement |
| --- | --- |
| NeoPixel data | PA1 and the level-shifter output: about 1.253 us per bit; 0 HIGH about 0.353 us, 1 HIGH about 0.700 us; 2160 data bits for 90 RGB pixels, GRB/MSB-first; reset LOW about 361 us; repeat with CAN and other tests active |
| AS5048A | SPI2 SCK PB13, MISO PB14, MOSI PB15 and CS PC6/PC7: mode 1, 16 bits, approximately 2.656 MHz, separate command and NOP response frames, CS gaps at least 1 us |
| OLED / TMC2240 | SPI3 SCK PC10, MISO PB4, MOSI PC12: mode 3, approximately 2.656 MHz; only the intended CS LOW; TMC reads use two 40-bit frames |
| Stepper STEP | PC0 or PA7: 256 pulses per burst, 500 Hz, 1 ms HIGH/LOW; inspect first/last edges and repeat with LED/CAN interrupts active |
| Stepper EN/DIR | PA6 or PB10 HIGH while idle, LOW during burst; PC1 or PB2 changes direction before pulses begin |
| MOSFET control | PB12: LOW at startup, one nominal 100 ms HIGH pulse after the startup wait, then LOW; load current is a separate measurement |
| CAN-FD | Check CANH/CANL with a suitable differential probe/analyzer: configured 1 Mbit/s arbitration and 5 Mbit/s data; IDs 1 and 2; watchdog/speed/acceleration registers present in position packets |
| Buttons/Hall/rotary | Released inputs near 3.3 V, asserted contacts near 0 V; inspect bounce/noise and confirm software reports one event or stable transition |

For the combined run, exercise both buttons, rotary knob/switch and each Hall
sensor while observing all OLEDs/LEDs. Check serial failure messages and the
over-20ms counter. A zero counter during a representative run is necessary
evidence for the timing budget; it is not a formal worst-case timing guarantee.

## Rotary encoder

PB6/PB7 remain assigned to TIM4 in CubeMX. The PCB test reads their input levels
without starting TIM4. Pull-ups were added for the direct-wired mechanical contacts.
A 1 ms SysTick sampler decodes complete quadrature cycles; reverse edges cancel
contact bounce and invalid two-bit jumps discard the partial cycle. Main-loop
polling at 20 ms alone can miss edges. No printing occurs in the interrupt.
The PEC11R-4220F-S0024 has 24 detents and 24 pulses; one full cycle is one count.
If wiring reverses A and B, the direction labels reverse.
The push switch uses 20 ms software debounce.

Reference: https://www.bourns.com/docs/product-datasheets/pec11r.pdf

This replaces the unfiltered TIM4 counting approach only inside PCB_TESTS.
The application's timer configuration is retained.

## AS5048A communication without a magnet

Two sensors use SPI2 and PC6/PC7 chip selects. The test reads stored zero-offset
registers, then sends an invalid-parity READ of the communication-error register.
It must observe the parity-error bit and then successfully clear it. This rejects
stuck-low MISO even when its all-zero read would otherwise pass parity validation.
No angle, magnitude, magnetic diagnostics, configuration writes or OTP writes are used.
MOSI must be connected; the three-wire MOSI-tied-high arrangement reads angles only.

The small C transport in Drivers/as5048a_stm32 is adapted from a GitHub MIT driver;
its provenance and local changes are documented there. Tests cover both chip
selects, response pipelining, corrupt parity, stuck-low/high MISO, timeout cleanup,
and absence of register writes. These are simulated protocol tests, not hardware proof.

## Digital Hall sensors

J0=PA4, J1=PC3 and J2=PC2 are active-low digital inputs with 3.3 V internal
pull-ups. J0 was incorrectly configured as a driven output; main.c and the .ioc
now agree on input mode. No pin assignments changed. The test reports initial
states and changes after a 20 ms stability interval, with no automatic motor action.

The supplied Amazon listing mixes A3144/OH3144/AH3144E names. Confirm the actual
package pin order before wiring. For the documented AH3144E, use a 5 V sensor
supply and common ground; its open-collector output is pulled up to 3.3 V,
not the sensor supply. External 4.7k–10k pull-ups to 3.3 V are preferable for
the PCB/cabled sensors. A disconnected input reads RELEASED and is not detected
as a wiring fault. Test each sensor with both magnet poles; it is unipolar.

Reference: https://32840900.s21i.faiusr.com/61/1/ABUIABA9GAAgr4b4wgYot8Dw6Ac.pdf

### End-effector zero reference

PC5 is reserved as EF_HALL, a GPIO input with an internal pull-up, for a fourth
active-low digital Hall sensor. It is STM32G474RET6 LQFP64 package pin 23 and
NUCLEO-G474RE Morpho CN10 pin 6 through solder bridge SB3. No previous CubeMX
assignment was moved. The firmware compile/link check passed after this addition.

PC5 also has an Arduino D0 route through SB19 and an optional ST-LINK UART route
through SB20. Reserve these aliases for the Hall signal: do not connect another
driven signal to them. SB3 must connect PC5 to CN10 pin 6; keep SB20 and the
PA3-to-D0 bridge SB22 open to preserve independence from the existing PA2/PA3
terminal. Physical solder-bridge configuration and continuity have not been measured.

This is a pin reservation and input initialization only, as requested. The existing
three-sensor Hall test and comprehensive test do not exercise EF_HALL, and no new
hardware test or homing routine was added. A future homing routine must establish
the zero angle from this input, then count commanded steps using the actual motor
step angle, microstep setting and transmission ratio. This single reference does
not provide continuous position feedback or detect missed steps.

Board reference: ST UM2505, Morpho connector and solder-bridge tables:
https://www.st.com/resource/en/user_manual/dm00556337-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf

## QDD100 CAN and motion

Reuses the existing moteus driver for IDs 1 and 2. Select QDD_COMPONENT_TEST for
nonblocking operation or QDD_BLOCKING_TEST alone for blocking CAN transactions.
Both stop/acknowledge both motors first, then move each through absolute output
targets -1, +1, 0 revolutions, one motor at a time. Speed is 0.05 rev/s (3 RPM),
acceleration 0.10 rev/s² and torque 2.0 Nm. These are test defaults, not calibrated
arm limits. Output units require the controller's existing rotor-to-output ratio
to be correct. Starting outside [-1,+1] fails without starting the sequence.
Five consecutive samples within 0.01 rev and 0.01 rev/s accept a target; reaching
it at the torque cap is not guaranteed. Movement times out after 60 s per target.

The 200 ms controller watchdog, velocity and acceleration fields are explicitly
enabled in the command format. Packet-level inspection found the existing serializer
also omits those registers entirely. A small PCB_TESTS adapter inserts their encoded
values after the existing packet's mode write; the driver library is left unchanged.
The mode write must come first because moteus clears its command fields on that
write. The adapter pads both position and STOP packets with protocol NOP (0x50)
to a valid CAN-FD payload length, avoiding the reused transport's zero padding.
Both test modes use this packet, with either a bounded response wait or polling.
CAN replies time out after 100 ms. Failures request STOP on both motors; lost CAN
cannot confirm stopping. Reset to retry; no automatic recalibration or recovery.
Blocking means waiting for the CAN reply, not assuming physical motion completed.
It is intentionally incompatible with COMPREHENSIVE_TEST.

STOP confirmation permits up to three STOP+query exchanges. Moteus reads status
separately from applying a new command, so the first reply may still report the
previous position mode even when STOP takes effect immediately afterward. A
non-STOPPED reply prints its actual mode and attempt number, then retries on the
next main-loop call. Only an explicit STOPPED reply advances the sequence; three
non-STOPPED replies fail. Each missing reply still fails after 100 ms, and controller
faults still fail immediately. `QDD ID 1 STOPPED confirmed.` should precede motor
2's movement. A stationary shaft alone is not a STOPPED-mode confirmation.
The committed host regression covers immediate and delayed STOP status in both
modes, plus persistent refusal to report STOPPED; the latter never starts motor 2.

The PCB-specific RX callback bounds interrupt work and rejects incomplete,
malformed, nonfinite or misaddressed replies before passing them to the existing
parser. It accepts the short register groups used by the default query. Extended
count reply groups are rejected, not silently interpreted by the existing parser.
The original application's RX callback is retained behind !PCB_TEST_MODE.
main.c/.ioc now allocate the extended CAN filter required by moteus_can_init.

Host simulation passed both sequencing modes, both motor IDs, target settling,
frame size checks, timeout and controller-fault paths under ASan/UBSan. Actual
movement, bus timing, torque, watchdog behavior and stopping require bench tests.
Expected output includes targets, feedback in millirevolutions, measured torque
in millinewton-metres, supply voltage in millivolts, reached messages,
then "QDD PASS: both sequences completed; both stopped."

### Follow-up: no-motion bench report

The reported log showed position near -0.002 rev, mode 10 and a movement timeout.
This confirms feedback was arriving, but does not identify the physical reason
for no motion. The original `run_fsm()` path calls `move_to_pos_non_block()`, then
`qdd_send_pos_non_block()`, which sets velocity to zero and max torque to 2.0 Nm.
The component test also uses zero velocity, but its initial torque cap was 0.10 Nm.
At the user's request, the cap is now 2.0 Nm to match that previously working
configuration; speed remains limited to 0.05 rev/s and acceleration to 0.10 rev/s².
Insufficient torque remains a possible cause of the original result pending a
bench comparison with the updated firmware.

The original test adapter incorrectly put limits before the mode write, so the
controller could discard those limits. That ordering and the zero padding are
corrected in PCB_TESTS. The added torque/voltage output supports further diagnosis;
these software fixes alone do not establish that physical motion is repaired.

Run `python3 PCB_TESTS/host/check_qdd.py` from the embedded project directory to
repeat the committed host regression with Clang and ASan/UBSan. It decodes actual
command packets, models command reset on mode writes, verifies both motors and
both sequencing modes, and exercises reply timeout and controller fault handling.
It also reconstructs the previous bad ordering and zero padding to verify that
the check catches them. It does not simulate motor dynamics or the HAL RX ISR.
The regression passes under ASan/UBSan. Complete Arm GNU firmware builds also
pass with QDD_COMPONENT_TEST and QDD_BLOCKING_TEST selected separately (buttons
and OLED enabled); neither image has been flashed by the agent.

References: https://mjbots.github.io/moteus/protocol/registers/,
https://mjbots.github.io/moteus/protocol/can/ and the mode-write handling in
https://github.com/mjbots/moteus/blob/main/fw/moteus_controller.cc.

## TMC2240 / two NEMA 14 channels

J2 uses PC0 (TIM1_CH1), PC1 DIR, PA6 EN and PC8 CS. EF rotation uses PA7
(TIM3_CH2), PB2 DIR, **PB10 EN** and PA15 CS. Both use SPI3. PB10 was unused
in the .ioc and confirmed unused in the user's wiring. ST UM2505 maps it to
Arduino D6/CN9 pin 7 and Morpho CN10 pin 25. It is a separate exposed GPIO;
no other pin assignments were moved. This is a document/configuration check,
not a physical continuity measurement. Do not electrically join PB10 and PA6.
Independent enables let either driver be disabled without affecting the other.

The original TMC2240 driver is reused with two cache instances instead of one.
A PCB_TESTS transport supports both CS pins and latches 2 ms SPI timeouts instead
of entering the application's Error_Handler. The original Core transport remains
available outside PCB test mode. PC1 was an input; it is now the required DIR
output in main.c and .ioc. Both enable outputs initialize HIGH (disabled).
Add external EN pull-ups on the PCB if disabled operation during reset is required.

Select STEPPER_J2_COMPONENT_TEST and/or STEPPER_EF_COMPONENT_TEST. Comprehensive
mode includes J2; EF remains opt-in because the second motor has not arrived.
Each selected channel checks version 0x40, configuration readback, and the driver's
actual EN/DIR input register. It sends 256 rising STEP edges at 500 Hz, disables,
waits 500 ms, reverses DIR, repeats, then disables. TIM1/TIM3 update interrupts
count complete PWM2 pulses; no blocking delay or step toggling in the main loop.
Hardware should show 1 ms LOW / 1 ms HIGH pulses. Completion is a pulse-count
result, not encoder confirmation of rotation. Interrupt latency and actual pulse
count/levels still need a logic-analyzer check.

Host simulation using the real TMC register/cache code passed both channels,
256 pulses in each direction, disable-on-completion and SPI-failure inhibition.
ARM compilation passed with warnings treated as errors.

Bench settings: SpreadCycle, 16 microsteps, current range 0 (1 A peak full scale),
GLOBALSCALER 148, IRUN 31 and IHOLD 16. The run setting is nominally about 0.41 A
RMS using the datasheet scaling, not a measured or motor-rated value. Adjust the
named constants for the actual motor and verify coil current. No distance or angle
is inferred from pulses because the motor step angle/mechanics are unconfirmed.
Driver undervoltage/error flags and SPI failures stop both selected channels;
failure to finish the pulse burst within 2 seconds also stops the test.
Power-up GSTAT flags are cleared once after configuration; later undervoltage,
driver errors, reset or register-reset flags stop the sequence.

For the reported J2 failure after SPI PASS, runtime diagnostics now distinguish
an SPI transfer failure from a GSTAT fault. A fault prints the raw GSTAT and
DRV_STATUS registers plus decoded bits after stopping both channels:

- `reset` / `register_reset`: device / register-map reset detected.
- `uv_cp` / `vm_uvlo`: charge-pump / motor-supply undervoltage detected.
- `drv_err`: driver shutdown; inspect DRV_STATUS for the detailed reason.
- `ot` / `otpw`: overtemperature shutdown / temperature prewarning.
- `s2ga` / `s2gb`: phase A / B short-to-ground detection.
- `s2vsa` / `s2vsb`: phase A / B short-to-supply detection.

If the detail read fails, DRV_STATUS is explicitly reported as unavailable.
The original screenshot did not contain these register values, so its cause is
not yet established. No current setting, fault mask or shutdown behavior was
relaxed. Host fault injection verified all five GSTAT bits and a runtime SPI
failure disable both channels; the J2 firmware compile/link build also passed.

Startup failures now print the failed check before the generic failure message:
raw IOIN, HAL SPI transfer status, actual/expected version and EN/DIR levels;
GLOBALSCALER/MRES configuration readback; GSTAT-clear transport failure; or PWM
configuration failure. Startup expects VERSION=0x40, EN=1 and DIR=0. A successful
HAL SPI transfer alone does not prove the chip responded, so check the returned
version too. EF uses PA15 CS, PB10 EN, PB2 DIR and PA7 STEP with the same SPI3
signals as J2. When reusing one driver on EF, select only the EF stepper test.

Existing end_effector.c has an undeclared ef in check_spin_err, old STEP_EN names,
and applies repetition-counter assumptions that do not cover TIM3. That application
file is left unchanged. The test implements its own small sequence in PCB_TESTS.

References: https://www.st.com/resource/en/user_manual/dm00556337-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf
and https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2240_datasheet.pdf

## Electromagnet / Adafruit 5648 MOSFET

MAGNET_COMPONENT_TEST defaults to 0 and is not automatically included by the
comprehensive flag. On 29 October 2026, the owner requested continuous activation
for pickup testing. With MAGNET_TEST_HOLD_ON=1 (the new default in magnet_test.h),
the test holds PB12 LOW, waits one second, then leaves it HIGH. Expected output:
armed, then "Magnet: ON (continuous). Remove load power to stop." There is no
automatic shutoff in this mode. Reset re-arms the test and turns it on again after
the startup wait; remove the load supply to end the pickup test.

Set MAGNET_TEST_HOLD_ON=0 to restore the 100 ms pulse. SysTick enforces the timed
mode's off deadline even if foreground printing or a blocking CAN transaction
takes longer. Timed mode prints armed, ON, then OFF/pulse complete. Both modes
verify the commanded GPIO sequence; neither reads current or magnetic feedback.
The 25 October designer handoff describes the earlier timed-pulse behavior.

The selected Adafruit 5648 module accepts 3.3 V control, switches a 3–30 V load,
and includes a flyback diode. Adafruit specifies 1.5 A continuous / 3 A peak.
The selected electromagnet's supply, current, and permissible energizing time
remain unconfirmed. Continuous-mode authorization is not verification of its
continuous-duty rating. No additional driver library is necessary.

Reference: https://www.adafruit.com/product/5648

Earlier host simulation passed single-pulse behavior, the 100 ms tick deadline, tick
wraparound and shutdown without foreground polling. ARM compilation also passed.
The 29 October update passed temporary sanitized host checks of both modes,
including startup timing, sustained ON, timed shutdown, reinitialization and tick
rollover. The CubeIDE-generated hold-mode build and timed-mode script build passed.
No hardware was flashed or physically tested by these checks.

## Combined display and loop timing

COMPREHENSIVE_TEST runs buttons, three OLEDs, the 90 LEDs, rotary encoder, both
AS5048As, three Hall inputs, nonblocking QDD tests and the J2 stepper test.
EF stepper and electromagnet require their own explicit flags even in this mode.
Each enabled component can also run independently before trying this combined test.

The button code still detects presses once; a read-and-clear event mask lets the
combined test toggle display-only states. All three screens retain "Screen 1/2/3"
and add "Button 1: ON/OFF", "Button 2: ON/OFF", and "LED: RED/GREEN/BLUE/WHITE/OFF".
The LED text reports the commanded color, not optical feedback. No pause/chess
state logic is introduced.

A full SSD1362 refresh sends 8192 data bytes per screen, too much for one 20 ms
iteration at the configured SPI speed. The combined display instead sends one
128-by-8 pixel strip (512 data bytes plus commands) per iteration. Eighteen strips
update all three status areas in about 360 ms when values stop changing. A rotating
cursor prevents rapid changes from continually restarting updates at Screen 1.
Initial full labels are sent before the timed loop. SPI errors disable updates.

main.c waits against a 20 ms iteration deadline instead of adding HAL_Delay(20)
after the work. SysTick keeps servicing the fast input/output hooks while it waits.
Comprehensive mode prints maximum foreground duration and the number of iterations
over 20 ms every five seconds using DWT cycle counts, including serial output.
This is on-target instrumentation, not a claim that the budget has passed on hardware.
Simultaneous serial messages or missing devices can cause overruns. ISR time during
the call is included; startup and the idle wait are excluded.

Host tests passed real U8g2 rendering and transport with labels preserved,
512-byte partial updates, progress during repeated changes, and timeout shutdown.
Button event tests passed bounce rejection, hold/release, simultaneous buttons,
and read-clear behavior. Existing LED waveform and scheduling simulations passed
again after the color getter was added. ARM compilation passed.
