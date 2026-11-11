# End-effector pickup and rotation

Select `END_EFFECTOR_TEST_MODE=1` for an isolated end-effector demo using the production
`Core/Src/end_effector.c` module. The NEMA 17 raises/lowers the assembly; the
NEMA 14 rotates the electromagnet. It sends no planar QDD motion commands.

The lift motion, TMC2240 checks, magnet timing, and holding behavior come from
`progress_demo`. Rotation extends the PCB-tested second stepper channel with
relative angle commands. No firmware was flashed and no new hardware validation
is claimed by the software checks.

## Running the demo

Manually establish the NEMA 17's upper reference position before reset. That
position is depth **0 mm**; positive depths move downward. No Hall homing occurs.
NEMA 14 commands are relative, so there is no required initial absolute angle.

1. A fresh **Button 1 / PB0** press lowers to 70 mm, turns the magnet on, waits
   500 ms, raises to 0 mm, and rotates the NEMA 14 by +90 degrees. The magnet
   and motor holding torque remain enabled after completion.
2. The next fresh Button 1 press lowers to 70 mm, turns the magnet off, waits
   5,000 ms for release, and raises to 0 mm. Rotation is not reset.
3. **Button 2 / PB1** stops motion and latches a halt. It preserves magnet state
   and healthy motor holding torque. Reset with the lift manually at zero to retry.

Holding Button 1 does not repeat. Presses during a sequence are discarded. A
button held at reset must be released and pressed again. A held Button 2 inhibits
starting; simultaneous start/halt presses select halt.

Edit these globals in `Core/Src/end_effector_demo.c`, or through the debugger
before starting a command:

| Setting | Default | Meaning |
| --- | --- | --- |
| `ef_demo_pickup_depth_mm` | 70 | Pickup and placement depth below zero |
| `ef_demo_carry_depth_mm` | 0 | Carry and return depth |
| `ef_demo_rotation_degrees` | +90 | Relative magnet rotation after each pickup |

Commands snapshot their settings. Repeated pickups add relative rotation;
placement does not unwind it. Choose directions/angles appropriate to the
electromagnet cable routing.

## Hardware and configuration

| Function | Driver | STEP | DIR | Enable (active LOW) | SPI3 CS |
| --- | --- | --- | --- | --- | --- |
| NEMA 17 lift | TMC ID 0 | PC0 / TIM1_CH1 | PC1 | PA6 | PC8 |
| NEMA 14 rotation | TMC ID 1 | PA7 / TIM3_CH2 | PB2 | PB10 | PA15 |
| Electromagnet | Active HIGH output | PB12 | — | — | — |

`Core/Inc/end_effector_config.h` defines the mechanics and tuning:

- Lift: 200 full steps/revolution, 16 microsteps, 8 mm lead screw, 400 STEP
  pulses/mm, 8,000 Hz. DIR HIGH moves down. Depth bounds are 0–200 mm.
- Rotation: owner-confirmed **400 full steps/revolution**, 16 microsteps,
  **assumed direct drive (1:1)**, 500 Hz, maximum ±360 degrees per command.
  The +90-degree default commands 1,600 pulses with direct drive. Set
  `EF_ROTATION_GEAR_RATIO` to motor revolutions per magnet revolution if geared.
- `EF_ROTATION_POSITIVE_DIR_HIGH` and `EF_LIFT_DOWN_DIR_HIGH` control polarity.
  Positive rotation is a configured direction, not a verified clockwise convention.
- `EF_LIFT_GLOBAL_SCALER` and `EF_ROTATION_GLOBAL_SCALER` independently default
  to 148, using the demo/PCB-tested TMC current configuration. NEMA frame size
  alone does not specify current rating.

Motion is inferred from commanded pulses, not measured position. The software
bounds do not establish mechanical clearance, and the halt button is a software
halt. Physical rotation direction, loaded motion/current, release behavior,
and pulse timing still need bench verification for this assembly.

## Building and checking

Run commands from `mcu_src/scara_chess_embedded`. An Arm GNU toolchain must be
on PATH, or pass `--cc /absolute/path/to/arm-none-eabi-gcc`.

```sh
python3 END_EFFECTOR_TESTS/build.py --output /tmp/end-effector-build
python3 END_EFFECTOR_TESTS/host/check_demo.py
python3 END_EFFECTOR_TESTS/host/check_end_effector.py
```

The build produces ELF, HEX, BIN, map, and configuration files without flashing.
The new module, SPI transport, and demo compile with warnings treated as errors.
The demo host check uses AddressSanitizer/UndefinedBehaviorSanitizer and checks
button debounce, sequence selection, holding, busy-press discard, and halt/fault
handling with simulated actuator calls. The driver host check exercises the real
end-effector/TMC implementation against simulated GPIO, SPI, timers, and time.

The existing regression checks remain available:

```sh
python3 ARM_TESTS/host/check_sequence.py
python3 ARM_TESTS/host/check_j2.py
python3 ARM_TESTS/host/check_qdd.py
python3 PCB_TESTS/host/check_qdd.py
python3 ARM_TESTS/build.py --output /tmp/arm-demo-build
python3 PCB_TESTS/build.py --output /tmp/pcb-tests-build
```

STM32CubeIDE includes the end-effector module and demo in both project
configurations. Rebuild the project to regenerate its existing Debug/Release
outputs. The default firmware runs the integrated SCARA motion FSM; the isolated demo is selected explicitly.

Mode selection is mutually exclusive:

| Build selection | Result |
| --- | --- |
| No test-mode definitions | Integrated motion FSM |
| `END_EFFECTOR_TEST_MODE=1`, `ARM_TEST_MODE=0`, `PCB_TEST_MODE=0` | Isolated end-effector demo |
| `ARM_TEST_MODE=1`, `PCB_TEST_MODE=0` | Existing progress demo |
| `PCB_TEST_MODE=1` | Existing PCB tests |
| `ARM_TEST_MODE=0`, `PCB_TEST_MODE=0`, `END_EFFECTOR_TEST_MODE=0` | Integrated motion FSM |

The ARM and PCB build scripts explicitly select their original modes. They also
compile the gated Core files so duplicate timer/SPI definitions are caught.

## Library integration

Initialize GPIO, SPI3, TIM1_CH1, and TIM3_CH2 as in `main.c`, then initialize one
physical assembly. For a custom application, disable all three demo/test modes
and use the module directly:

```c
EndEffector_t *ef = end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1);
if (ef == NULL) {
    /* Initialization failed; do not start motion. */
    return;
}

bool accepted = end_effector_pickup(ef, 70.0f, 0.0f, 90.0f);
/* After accepted, service end_effector_run(ef) every 20 ms or faster.
 * Once !end_effector_check_busy(ef), require end_effector_error(ef) == EF_OK
 * before treating the command as successfully completed. */
```

The module supplies TIM1 update and TIM3 IRQ handlers in its selected mode;
do not install duplicate handlers. Call `end_effector_tick()` from SysTick
after `HAL_IncTick()`. It enforces motion deadlines without SPI or logging.
Call `end_effector_run(ef)` in the foreground at least every 20 ms; all TMC
diagnostics and sequence transitions occur there. The supplied demo wires both
calls already. Keep interrupts enabled while waiting for motion.

`end_effector_move_to_height()` uses absolute lift depth. The legacy
`end_effector_move_z()` retains signed displacement semantics.
`end_effector_rotate()` accepts signed relative output degrees.
`end_effector_pickup()` and `end_effector_place()` include magnet dwell and
lift sequencing. These calls return acceptance, not completion, and reject
commands while busy. Direct magnet functions switch immediately; callers using
them must provide their own dwell before moving.

`end_effector_halt()` preserves the magnet and latches `EF_HALTED`. Diagnostic
faults also latch and stop motion; an affected driver may be disabled. Explicit
demagnetization is permitted when idle after a fault. Destruction disables both
motors and the magnet, so support/remove any held piece before destroying the
assembly and establishing a new manual zero.
