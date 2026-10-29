#ifndef LED_STRIP_H
#define LED_STRIP_H
#include <stdbool.h>
#include <stdint.h>
#include "control_types.h"

#define LED_STRIP_PIXELS 90U
/* Software status brightness choice; this is not a power/current rating. */
#define LED_STRIP_STATUS_MAX 25U
#define LED_STRIP_TIMER_HZ 170000000U
#define LED_STRIP_PERIOD_TICKS 213U
#define LED_STRIP_ZERO_HIGH_TICKS 60U
/* 113/170 MHz = 664.7 ns high; (213-113)/170 MHz = 588.2 ns low.
 * Keep T1L >=580 ns for the WS2812B-V5 p3 timing requirement:
 * https://www.world-semi.co.kr/_files/ugd/89cd03_1023b0e9d135431aa1e6491bfc318112.pdf
 * Nominal values also fit the WS2812/WS2812B/SK6812 sheets hosted by Adafruit.
 * Receiver waveform and actual delivered pixel revision require bench checks. */
#define LED_STRIP_ONE_HIGH_TICKS 113U
#define LED_STRIP_RESET_SLOTS 256U
#define LED_STRIP_FRAME_SLOTS (2U + LED_STRIP_PIXELS * 24U + LED_STRIP_RESET_SLOTS)
#define LED_STRIP_TIMEOUT_MS 20U
#define LED_STRIP_MIN_RESET_MS 2U

/* Call these from the foreground. Init/stop queue black; tick must continue
 * even when the LED component is deselected. Requests during a transfer only
 * replace the pending RGB value, never the DMA-owned buffer. */
void led_strip_init(void);
bool led_strip_set_status(uint8_t red, uint8_t green, uint8_t blue);
void led_strip_tick(uint32_t now);
void led_strip_stop(void);
/* Healthy means the local timer/DMA path has not faulted. It cannot establish
 * strip presence, supply integrity, or whether the LEDs displayed the frame. */
bool led_strip_healthy(void);
motion_result_t led_strip_last_result(void);
#endif
