# Firmware flash targets

- “Flash to PCB” means the custom STM32G474RBT6. Build with `mcu_src/chess_game_rbt6/build.py` and program `mcu_src/chess_game_rbt6/build/chess_game.hex` through the PCB’s SWD probe.
- “Flash to dev board” or “flash to Nucleo” means the NUCLEO-G474RE. Build with `dev_board_src/build.py` and program `dev_board_src/build/chess_game_nucleo_g474re.hex` through that board’s onboard ST-LINK.
- For either target, select the probe connected to the requested board. Use the enumerated probe serial when multiple probes are connected.
