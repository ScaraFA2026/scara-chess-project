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
