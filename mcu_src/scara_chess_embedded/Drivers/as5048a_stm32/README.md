# AS5048A register transport

C adaptation of the parity and pipelined register-read implementation in
[vmmaniar/bldc-foc-driver](https://github.com/vmmaniar/bldc-foc-driver/blob/48cbc0da025a9990ee9b18acea2eb5527d16b9fe/firmware/Core/Src/encoder_as5048a.c),
revision `48cbc0da025a9990ee9b18acea2eb5527d16b9fe`. MIT license retained.

The original direct-register SPI1 transport was replaced with bounded STM32 HAL
SPI transfers and per-device chip selects. The original NOP read frame had invalid
parity; this adapter uses the datasheet's literal 0x0000 NOP. Receive parity and
error flags are checked, and 1 us chip-select gaps use the initialized DWT counter.
Angle conversion APIs were omitted because this sprint tests communication only.

Add `Drivers/as5048a_stm32/Inc` to includes and compile `Src/as5048a.c`.
SPI2 is already configured for mode 1, 16-bit transfers and approximately 2.66 MHz.
Connect MOSI as well as MISO, SCK, CS and common ground. With MOSI tied high
(the sensor's three-wire angle-only mode), arbitrary registers cannot be read.

Reference: https://download.mikroe.com/documents/datasheets/AS5048A_datasheet.pdf
