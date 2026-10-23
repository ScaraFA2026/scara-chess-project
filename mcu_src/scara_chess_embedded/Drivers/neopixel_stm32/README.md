# NeoPixel STM32 driver

Imported from [Crazy-Geeks/STM32-ARGB-DMA](https://github.com/Crazy-Geeks/STM32-ARGB-DMA/tree/a47062d56d2855750382ebedf017d0f58135fedd),
revision `a47062d56d2855750382ebedf017d0f58135fedd`, under the included MIT license.
The files in `Inc` and `Src` come from upstream's `Library` directory.

## Project configuration

- Adafruit [product 2536](https://www.adafruit.com/product/2536): 90 RGB pixels.
  The upstream `WS2812` selector means 24-bit GRB, including compatible SK6812
  **RGB** pixels. Upstream's `SK6812` selector means RGBW and is unsuitable here.
- PA1, TIM2 channel 2; DMA1 channel 2, TIM2_CH2 request, circular mode,
  word memory/peripheral alignment. DMA interrupts refill a two-pixel buffer
  every approximately 30 microseconds during a frame and stop after reset.
- At the current 170 MHz timer clock: prescaler 0, ARR 212, 213 ticks per bit
  (1.253 microseconds). A zero uses CCR 60 (0.353 microseconds high);
  a one uses CCR 119 (0.700 microseconds high). Twelve zero-filled pixel slots
  follow the data, providing over 300 microseconds low before completion.
- No gamma adjustment. The test supplies RGB values of 25 out of 255.

These timings fit the [SK6812 RGB datasheet](https://www.adafruit.com/images/product-files/1138/SK6812%20LED%20datasheet%20.pdf)
and the longer reset interval in [Adafruit's protocol guidance](https://learn.adafruit.com/adafruit-neopixel-uberguide/advanced-coding).
Verify PA1 with a scope or logic analyzer on hardware, including when other
interrupts are active: each DMA buffer refill must finish within one pixel slot.

## Local adaptations

- Selected 90 pixels, TIM2_CH2, and the project's DMA handle.
- Corrected upstream's APB clock selection and rounded timer/duty calculations.
- Extended the reset-low period from two pixel slots to twelve.
- Removed indefinite DMA-start retries. Start/transfer errors return
  `ARGB_ERROR`; transfer errors force the output low.
- Initialized the buffer position before enabling DMA to avoid a callback race.
- Made the unused RGBW white-channel setter a no-op for RGB strips.

Call `ARGB_Init()` once after peripheral setup. It includes a 1 ms startup delay.
Only modify pixels and call `ARGB_Show()` while `ARGB_Ready() == ARGB_READY`.
`ARGB_Show()` starts an asynchronous frame; readiness includes the reset interval.
This driver owns TIM2_CH2 and DMA1_Channel2. Do not use them elsewhere.

For CubeIDE, compile `Src/ARGB.c` and `PCB_TESTS/src/led_test.c`, and add
`Drivers/neopixel_stm32/Inc` to the compiler include paths alongside
`PCB_TESTS/include`. Keep the project's normal math-library linkage for the
upstream HSV conversion functions.

Enable `LED_COMPONENT_TEST` in `PCB_TESTS/include/tests.h` (enabled by default).
The entire strip cycles red, green, blue, white, and off at one-second intervals,
printing the submitted color through the existing serial printf.
Hardware confirmation is required; a submitted frame is not an LED acknowledgment.
