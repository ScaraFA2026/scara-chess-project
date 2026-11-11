# Integrated SCARA motion FSM

`feat/fsm` integrates the switch-homed QDD module and the NEMA 17/NEMA 14
end-effector module using `progress_demo` commit `bc057de` as the baseline.
The integrated FSM is the default firmware mode. The original ARM demo and
PCB tests remain explicitly selectable.

## Startup and motion

Manually establish the lift's upper reference before reset. The NEMA 17 startup
position is **0 mm**; positive depth moves down. QDD homing runs automatically by
default, establishes volatile zero in each motor, and waits for both joints to
settle before `READY`. A fresh Button 1 press or CAN move starts one cycle:

1. Raise to carry depth, then move the planar joints to the pickup coordinates.
2. Lower, turn the magnet on, wait 500 ms, raise to carry depth, then apply the
   requested relative NEMA 14 rotation.
3. Move to placement coordinates, lower, turn the magnet off, wait 5000 ms,
   then raise to return depth.
4. Return the planar joints to configured home coordinates and report completion.

Return depth must be at or above carry depth. Planar moves are never dispatched
while the end effector is busy or below carry depth. Both QDDs receive continuous
foreground service during lift/rotation/dwell. End-effector deadlines run from
SysTick and timer interrupts count pulses.

J0/J1 command coordinates are **absolute output revolutions from homed zero**.
Lift coordinates are **absolute mm down from startup zero**. Magnet rotation is
**relative degrees**, accumulates over cycles, and is not unwound at placement or
return-home. The caller must manage cable routing and cumulative rotation.

Button 2 or CAN ID 8 requests a software halt. Errors and phase timeouts latch
`BAD_STATE`, stop motion, retain magnet state, and continue bounded QDD STOP
retries. Reset after restoring the lift reference is required to recover. This
is not a hardware emergency-stop system. Busy button/CAN requests are discarded;
held start buttons do not repeat and a button held at boot must be released first.
A receive backlog is drained before `READY` so stale moves cannot replay.

## Configuration

Edit headers in `Core/Inc`, or pass `--define NAME=VALUE` to the build script.
All direction/speed/travel defaults require review for the assembled mechanism.

| Header | Important settings |
| --- | --- |
| `motion_config.h` | QDD IDs/gearing; `FSM_AUTO_HOME`; carry/return/home/demo coordinates; buttons/polarity; optional OLED; CAN IDs; polling budget and phase deadlines |
| `qdd_homing_config.h` | Switch pins/polarity/pull; `QDD_J0_HOME_DIRECTION`, `QDD_J1_HOME_DIRECTION`; homing order; travel/speed/torque/debounce/timeout; feedback/settling limits |
| `end_effector_config.h` | Lift steps/lead/microsteps/pulse rate; NEMA 14 steps/gearing/direction; current scalers; depth/rotation bounds; magnet dwell |

**Both QDD home directions default to 0 and refuse homing until configured.**
Set each to the physically verified `+1` or `-1`. J0 defaults to PA4, J1 to PC3,
both active LOW with pull-ups. Homing order 0 is J0 then J1; 1 reverses the order;
2 homes both together. An initially active switch causes a bounded backoff before
seeking. Switch contact is stopped/debounced, zeroed in the motor, and verified.
The zero is not saved persistently; home again after power-up. The AS5048A driver
is retained but inactive in this motion path.

Baseline defaults:

- QDD motor IDs 1 and 2, gear ratios 1. Normal moves use 0.05 rev/s,
  0.10 rev/s², and 2 Nm bounds. Targets on the disallowed side of each switch
  or outside configured bounds are rejected.
- NEMA 17: 200 full steps/rev, 16 microsteps, 8 mm lead, **400 pulses/mm**,
  8000 Hz, DIR HIGH down, depth bound 0–200 mm. Position is a commanded-step
  estimate, not a measurement of actual lift position.
- NEMA 14: **400 full steps/rev**, 16 microsteps, assumed 1:1 gearing,
  500 Hz, relative commands up to ±360 degrees. Configure
  `EF_ROTATION_POSITIVE_DIR_HIGH` and `EF_ROTATION_GEAR_RATIO` for the assembly.
- Button cycle: pick J0/J1 = 0/0 rev, place = -0.15/-0.15 rev, pick/place depth
  70 mm, carry/return depth 0 mm, rotation 0 degrees. These are homed absolute
  coordinates; unlike the original demo they are not offsets from a captured
  start position. Review them against the switch configuration and clearance.
- `FSM_AUTO_HOME=0` waits for CAN ID 3 or Button 1 before homing. A subsequent
  fresh Button 1 press starts the demo. `FSM_ENABLE_OLED=0` by default;
  `FSM_ENABLE_BUTTONS=1` with active-LOW PB0/PB1 and 20 ms debounce.

Generated GPIO/timer/SPI mappings in `main.h` and `main.c` remain the authority
for peripheral wiring. Changing a pin used by a timer/SPI alternate function
also requires the corresponding generated peripheral mapping.

## CAN protocol

Use standard 11-bit identifiers. All IDs below can be changed in `motion_config.h`.

| ID | Direction | Function |
| --- | --- | --- |
| 3 | Host → STM32 | Home from WAIT; in READY resend homed status without rehoming |
| 4 | STM32 → host | Homing complete and both joints settled |
| 5 | Host → STM32 | Pick/place command, accepted only in READY |
| 6 | STM32 → host | Placement and return-home complete |
| 7 | STM32 → host | Latched fault |
| 8 | Host → STM32 | Software halt |

Control IDs 3 and 8 require a **one-byte DATA frame containing zero**. Status
frames contain one zero byte and repeat every 250 ms until superseded or a move
starts. Repeated init/home requests cannot clear a fault.

ID 5 accepts exactly **24 or 32 bytes**, with little-endian IEEE 754 float32 fields:

| Byte offset | Value | Units |
| --- | --- | --- |
| 0 | Pickup J0 | Absolute output rev from switch zero |
| 4 | Pickup J1 | Absolute output rev from switch zero |
| 8 | Pickup depth | Absolute mm down from startup lift zero |
| 12 | Placement J0 | Absolute output rev from switch zero |
| 16 | Placement J1 | Absolute output rev from switch zero |
| 20 | Placement depth | Absolute mm down from startup lift zero |
| 24 | Rotation, 32-byte format only | Relative magnet degrees |
| 28–31 | Padding, 32-byte format only | All four bytes must be zero |

The 24-byte format uses `FSM_DEFAULT_ROTATION_DEG`. **28 bytes is not a CAN-FD
wire length.** Example serialization, using application-selected validated targets:

```python
payload_24 = struct.pack('<6f', pick_j0, pick_j1, pick_mm,
                         place_j0, place_j1, place_mm)
payload_32 = struct.pack('<7f4x', pick_j0, pick_j1, pick_mm,
                         place_j0, place_j1, place_mm, relative_rotation_deg)
```

Nonfinite values, invalid depths/targets/rotation, malformed lengths, nonzero
padding, remote frames and extended identifiers are rejected without leaving READY. CAN receive error
or overflow latches a fault. Incoming traffic is processed with a bounded budget;
commands while busy are not queued for a later cycle.

## Build and verification

Run from `mcu_src/scara_chess_embedded`. Put Arm GNU on PATH or pass the compiler
path explicitly. The default build compiles but intentionally refuses to home
until the two direction parameters are configured.

```sh
python3 FSM_TESTS/build.py --cc /absolute/path/to/arm-none-eabi-gcc
```

To override settings, use the physically verified per-joint signs. The following
shows syntax only; replace the shell variables with verified `1` or `-1` values:

```sh
python3 FSM_TESTS/build.py --cc /absolute/path/to/arm-none-eabi-gcc \
  --define "QDD_J0_HOME_DIRECTION=$VERIFIED_J0_DIRECTION" \
  --define "QDD_J1_HOME_DIRECTION=$VERIFIED_J1_DIRECTION"
```

The script produces ELF, HEX, BIN, map, and `build_config.json` under
`FSM_TESTS/build` (or `--output /path`). It does not flash hardware.
Core application sources compile with warnings treated as errors.

```sh
python3 FSM_TESTS/host/check_fsm.py
python3 FSM_TESTS/host/check_fsm.py --define FSM_CAN_RX_BUDGET=1
python3 FSM_TESTS/host/check_fsm.py --define FSM_AUTO_HOME=0
python3 FSM_TESTS/host/check_fsm.py --define FSM_BUTTON_ACTIVE_HIGH=1
python3 FSM_TESTS/host/check_scara.py
python3 QDD_TESTS/host/check.py
python3 END_EFFECTOR_TESTS/host/check_end_effector.py
python3 END_EFFECTOR_TESTS/host/check_config.py
python3 END_EFFECTOR_TESTS/host/check_demo.py
```

FSM host checks use the production FSM with simulated actuators, buttons, CAN,
and time under AddressSanitizer/UndefinedBehaviorSanitizer. They cover ordering,
both-joint settling, invalid commands, held/bouncing/busy buttons, non-replay of
queued CAN moves, continuous actuator service, command failures, receive
errors/overflow, timeouts/tick wraparound, latched faults and status retries.
The adapter harness exercises the actual `scara.c`, including all homing orders
and coordinated service. QDD and end-effector tests cover the production modules
with simulated peripheral responses; they do not establish physical accuracy.

Retained regression runners:

```sh
python3 ARM_TESTS/host/check_sequence.py
python3 ARM_TESTS/host/check_j2.py
python3 ARM_TESTS/host/check_qdd.py
python3 PCB_TESTS/host/check_qdd.py
python3 ARM_TESTS/build.py --output /tmp/arm-demo-build
python3 PCB_TESTS/build.py --output /tmp/pcb-tests-build
```

Verification completed November 11, 2026: the listed FSM, adapter, QDD,
end-effector, ARM and PCB host checks passed. The FSM also passed the active-HIGH
button variant. Compile/link builds passed for the default FSM, the
OLED/custom-CAN-ID/buttons-disabled FSM configuration, the retained ARM and PCB
runners, and the isolated end-effector runner. QDD checks include both homing
directions/polarities, initial contact/backoff, zero verification, bounce,
travel limits, faults, motor reset and clock rollover. End-effector checks
include direction variants and 8/32 microsteps with 2:1 rotation gearing.

Select exactly one mode: default FSM, `ARM_TEST_MODE=1`, `PCB_TEST_MODE=1`, or
`END_EFFECTOR_TEST_MODE=1`. Each dedicated build script sets its own selection.
Firmware builds and host checks are software validation. No flashing or new
physical testing was performed for this integration; homing, loaded motion,
release behavior, cable clearance and return repeatability still need bench checks.
