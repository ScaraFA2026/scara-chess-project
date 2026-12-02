# NUCLEO-G474RE chess controller

This target runs the Jetson chess game on the Nucleo’s STM32G474RET6. It uses the same CAN-FD protocol, motion controller, OLED interface and Jetson calibration as the PCB firmware. The STM32 checks its peripherals at startup and waits for a game move before homing or transferring a piece.

## Build and program

From the repository root, run the following command with Arm GNU on your path. With STM32CubeIDE’s bundled compiler, append `--cc /path/to/arm-none-eabi-gcc`.

```sh
python3 dev_board_src/build.py
```

The default build writes `dev_board_src/build/chess_game_nucleo_g474re.hex`, plus ELF and BIN files. It uses the RE startup assembly and the 512 KB RE flash linker script. The source links under `Game` and `Core` keep both boards on the integrated application and drivers. The CubeMX configuration is under `cubemx/`. The Python build is the firmware entry point.

For a requested dev-board flash, connect the Nucleo’s onboard ST-LINK over USB. Enumerate SWD probes and substitute the Nucleo’s serial in the programming command. The final option resets the MCU into the game firmware after verification.

```sh
STM32_Programmer_CLI -l st-link
STM32_Programmer_CLI -c port=SWD sn=NUCLEO_PROBE_SERIAL -d dev_board_src/build/chess_game_nucleo_g474re.hex -v -rst
```

## Wiring assumptions

| Interface | Nucleo MCU signals |
| --- | --- |
| External MCP2562FD | PA12 TX, PA11 RX. The game uses CAN FD at 1 Mbit/s nominal and 5 Mbit/s data. |
| TMC2240 and OLED SPI3 | PC10 SCK, PC12 MOSI, PB4 MISO for the TMCs |
| Z TMC2240 | PC0 STEP, PC1 DIR, PA6 enable, PC8 select |
| Wrist TMC2240 | PA7 STEP, PB2 DIR, PB10 enable, PA15 select |
| Normally open home switches | PA4 J0, PC3 J1, PC2 J2 (Z lift). Each switch closes to ground. |
| Magnet MOSFET | PB12, active high |
| OLED controls | PC9, PA8, PA9 selects. PC11 reset, PA10 D/C. |
| Game controls | External turn button PB0, rotary A/B on PB6/PB7 |

The game uses the stepper drivers and OLEDs on SPI3. It does not require the omitted AS5048A encoders or addressable LEDs. The integrated UI displays game information on OLED1 and OLED2.

The documented MB1367 harness expects **SB36 closed and SB37 open** for PC0 at CN7-38 and a separate PA15 at CN7-17. It expects **SB35 closed and SB34 open** for PC1 at CN7-36. Check these against the physical board before enabling the drivers. See the solder bridge and ST morpho connector tables in [ST UM2505](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf).

Run the shared protocol and motion simulations with `python3 mcu_src/chess_game_rbt6/host/check.py`. Bring-up on the wired Nucleo still requires checking switch polarity, CAN communication and actuator directions.
