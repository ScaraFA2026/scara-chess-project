# PCB test implementation notes

All component tests require physical validation; host tests and compilation do not prove wiring.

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

## QDD100 CAN and motion

Reuses the existing moteus driver for IDs 1 and 2. Select QDD_COMPONENT_TEST for
nonblocking operation or QDD_BLOCKING_TEST alone for blocking CAN transactions.
Both stop/acknowledge both motors first, then move each through absolute output
targets -1, +1, 0 revolutions, one motor at a time. Speed is 0.05 rev/s (3 RPM),
acceleration 0.10 rev/s² and torque 0.10 Nm. These are test defaults, not calibrated
arm limits. Output units require the controller's existing rotor-to-output ratio
to be correct. Starting outside [-1,+1] fails without starting the sequence.
Five consecutive samples within 0.01 rev and 0.01 rev/s accept a target; reaching
it at the torque cap is not guaranteed. Movement times out after 60 s per target.

The 200 ms controller watchdog, velocity and acceleration fields are explicitly
enabled in the command format: the existing library otherwise silently omits them.
CAN replies time out after 100 ms. Failures request STOP on both motors; lost CAN
cannot confirm stopping. Reset to retry; no automatic recalibration or recovery.
Blocking means waiting for the CAN reply, not assuming physical motion completed.
It is intentionally incompatible with COMPREHENSIVE_TEST.

The PCB-specific RX callback bounds interrupt work and rejects incomplete,
malformed, nonfinite or misaddressed replies before passing them to the existing
parser. It accepts the short register groups used by the default query. Extended
count reply groups are rejected, not silently interpreted by the existing parser.
The original application's RX callback is retained behind !PCB_TEST_MODE.
main.c/.ioc now allocate the extended CAN filter required by moteus_can_init.

Host simulation passed both sequencing modes, both motor IDs, target settling,
frame size checks, timeout and controller-fault paths under ASan/UBSan. Actual
movement, bus timing, torque, watchdog behavior and stopping require bench tests.
Expected output includes targets, feedback in millirevolutions, reached messages,
then "QDD PASS: both sequences completed; both stopped."

References: https://mjbots.github.io/moteus/protocol/registers/
and https://mjbots.github.io/moteus/guides/configuration/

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

Existing end_effector.c has an undeclared ef in check_spin_err, old STEP_EN names,
and applies repetition-counter assumptions that do not cover TIM3. That application
file is left unchanged. The test implements its own small sequence in PCB_TESTS.

References: https://www.st.com/resource/en/user_manual/dm00556337-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf
and https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2240_datasheet.pdf

## Electromagnet / Adafruit 5648 MOSFET

MAGNET_COMPONENT_TEST defaults to 0 and is not automatically included by the
comprehensive flag. The test holds PB12 LOW, waits one second, drives HIGH for
100 ms, and returns LOW once per reset. SysTick enforces the off deadline even
if foreground printing or a blocking CAN transaction takes longer. Expected
serial output: armed, ON, then OFF/pulse complete. This verifies the commanded
GPIO sequence; there is no current or magnetic-field feedback for this output.

The selected Adafruit 5648 module accepts 3.3 V control, switches a 3–30 V load,
and includes a flyback diode. Adafruit specifies 1.5 A continuous / 3 A peak.
The actual electromagnet remains unspecified: its supply, current, and permissible
energizing time must be checked before attaching it. The 100 ms test pulse is a
software test setting, not a verified load rating. Start with the module indicator
or a suitable dummy load. No additional driver library is necessary.

Reference: https://www.adafruit.com/product/5648

Host simulation passed single-pulse behavior, the 100 ms tick deadline, tick
wraparound and shutdown without foreground polling. ARM compilation also passed.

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
