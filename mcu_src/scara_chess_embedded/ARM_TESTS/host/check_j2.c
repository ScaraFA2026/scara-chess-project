/* Real J2 adapter and TMC register/cache implementation with simulated GPIO,
 * timer and SPI. This checks command generation, not shaft movement. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "j2_hal.h"
#include "arm_tests.h"
#include "TMC2240.h"
#include "arm_j2.h"
GPIO_TypeDef gpio_a, gpio_b, gpio_c;
TIM_TypeDef timer;
TIM_HandleTypeDef htim1 = { &timer };
SPI_HandleTypeDef hspi3;
RCC_TypeDef rcc;
static uint32_t now, pulse_us, registers[128];
static uint8_t requested;
static bool spi_failure;
extern void TIM1_UP_TIM16_IRQHandler(void);
uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 170000000U; }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
  if (state) port->pins |= pin; else port->pins &= ~pin;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx, uint16_t count, uint32_t timeout) {
  assert(spi == &hspi3 && count == 5 && timeout == 2);
  assert(!(gpio_c.pins & CS_J2_SETUP_Pin));
  if (spi_failure) return HAL_ERROR;
  registers[TMC2240_IOIN] = 0x40000000U |
    ((gpio_a.pins & STEP_J2_EN_Pin) ? TMC2240_DRV_ENN_MASK : 0) |
    ((gpio_c.pins & DIR_J2_Pin) ? TMC2240_DIR_MASK : 0);
  uint32_t value = registers[requested];
  rx[0] = 0; rx[1] = value >> 24; rx[2] = value >> 16; rx[3] = value >> 8; rx[4] = value;
  uint8_t address = tx[0] & 0x7f;
  if (tx[0] & 0x80) {
    value = (uint32_t)tx[1] << 24 | (uint32_t)tx[2] << 16 | (uint32_t)tx[3] << 8 | tx[4];
    if (address == TMC2240_GSTAT) registers[address] &= ~value;
    else registers[address] = value;
  } else requested = address;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *t, TIM_OC_InitTypeDef *p, uint32_t c) { (void)t; (void)c; assert(p->OCMode == TIM_OCMODE_PWM2 && p->Pulse == 62); return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t, uint32_t c) { (void)c; t->Instance->CR1 &= ~TIM_CR1_CEN; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t c) { (void)c; t->Instance->CR1 |= TIM_CR1_CEN; return HAL_OK; }
void HAL_NVIC_SetPriority(unsigned a, unsigned b, unsigned c) { (void)a; assert(b == 2); (void)c; }
void HAL_NVIC_EnableIRQ(unsigned a) { (void)a; }
static void pulse(void) { assert(timer.CR1 & TIM_CR1_CEN); pulse_us += 125; now += pulse_us / 1000; pulse_us %= 1000; timer.SR |= TIM_FLAG_UPDATE; TIM1_UP_TIM16_IRQHandler(); arm_j2_tick(); }
static void finish(unsigned n) { for (unsigned i=0;i<n;i++) pulse(); assert(!(timer.CR1 & TIM_CR1_CEN)); arm_j2_run(); assert(!arm_j2_busy()); assert(!(gpio_a.pins & STEP_J2_EN_Pin)); }
static void reset(void) { pulse_us=0; memset(registers,0,sizeof registers); registers[TMC2240_GSTAT]=0x1f; spi_failure=false; timer=(TIM_TypeDef){0}; assert(arm_j2_init()); assert(gpio_a.pins & STEP_J2_EN_Pin); }
int main(void) {
  reset(); assert(timer.PSC==169 && timer.ARR==124); assert(!arm_j2_failed());
  assert(!arm_j2_move_to(NAN)); assert(!arm_j2_move_to(-1)); assert(!arm_j2_move_to(201));
  assert(arm_j2_move_to(0)); assert(!(gpio_a.pins & STEP_J2_EN_Pin)); assert(!arm_j2_busy());
  /* Prusa 1.8-degree motor, 16 microsteps and 8 mm lead: 400 pulses/mm. */
  assert(arm_j2_move_to(0.32f)); assert(!!(gpio_c.pins & DIR_J2_Pin) == ARM_J2_DOWN_DIR_HIGH); assert(!arm_j2_move_to(1)); finish(128); assert(fabsf(arm_j2_height()-.32f)<1e-6);
  assert(arm_j2_move_to(0)); assert(!!(gpio_c.pins & DIR_J2_Pin) == !ARM_J2_DOWN_DIR_HIGH); finish(128); assert(arm_j2_height()==0);
  assert(arm_j2_move_to(.002f)); finish(1); assert(arm_j2_move_to(.0022f)); assert(!arm_j2_busy()); assert(arm_j2_move_to(0)); finish(1); assert(arm_j2_height()==0);
  assert(arm_j2_move_to(1)); pulse(); pulse(); arm_j2_halt(); assert(!arm_j2_busy() && !(timer.CR1&TIM_CR1_CEN)); assert(!(gpio_a.pins&STEP_J2_EN_Pin)); assert(fabsf(arm_j2_height()-.005f)<1e-6);
  reset(); assert(arm_j2_move_to(1)); now+=1049; arm_j2_tick(); assert(!arm_j2_failed() && arm_j2_busy()); now++; arm_j2_tick(); assert(arm_j2_failed() && !arm_j2_busy()); assert(!(timer.CR1&TIM_CR1_CEN)); assert(!(gpio_a.pins&STEP_J2_EN_Pin)); assert(!arm_j2_move_to(0)); arm_j2_run();
  reset(); assert(arm_j2_move_to(0)); registers[TMC2240_GSTAT]=0x10; now+=100; arm_j2_run(); assert(arm_j2_failed() && (gpio_a.pins&STEP_J2_EN_Pin));
  reset(); assert(arm_j2_move_to(1)); spi_failure=true; now+=100; arm_j2_run(); assert(arm_j2_failed() && (gpio_a.pins&STEP_J2_EN_Pin)); assert(gpio_c.pins&CS_J2_SETUP_Pin);
  puts("PASS J2 exact pulse counts, direction reversal, absolute rounding, hold, halt, timeout, driver and SPI faults");
}
