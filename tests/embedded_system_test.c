/* Real runtime/protocol/SCARA/game/sequence/QDD/moteus/Z/rotation/AS5048A/UI/LED
 * logic. Board configuration, HAL clocks/RNG/GPIO/CAN/SPI, timer edge models,
 * LED DMA completion, decoded UART frames and OLED rendering are test adapters.
 * UART framing/registers/IRQs are tested separately in test_host_uart.c.
 * Generated startup
 * and board clock initialization are not linked. QDD feedback models exact
 * target tracking, not dynamics; the timer model advances in 1 ms steps.
 * All geometry/register values here are artificial software fixtures.
 * This proves modeled software behavior, not electrical or physical motion. */
#include "system_stubs/stm32g4xx_hal.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../mcu_src/scara_chess_embedded/Core/Src/app_runtime.c"
#include "TMC2240.h"
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static qdd_stop_policy_t review_policy = QDD_STOP_COAST;

GPIO_TypeDef fake_gpio[3];
TIM_TypeDef fake_tim, fake_tim2, fake_tim3, fake_tim4;
uint32_t fake_primask;
RCC_TypeDef fake_rcc;
RNG_TypeDef fake_rng;
CoreDebug_Type fake_core;
DWT_Type fake_dwt;
uint32_t SystemCoreClock = 170000000U;
FDCAN_HandleTypeDef hfdcan1;
SPI_HandleTypeDef hspi2 = {.Init = {16, 0, 1, 0}},
                  hspi3 = {.Init = {8, 1, 1, 0}};
TIM_HandleTypeDef htim1 = {.Instance = &fake_tim, .Init = {.Prescaler = 169}},
                  htim3 = {.Instance = &fake_tim3, .Init = {.Prescaler = 169}},
                  htim4 = {.Instance = &fake_tim4};
static DMA_HandleTypeDef led_dma = {
    .Init = {DMA_REQUEST_TIM2_CH2, DMA_NORMAL, DMA_MEMORY_TO_PERIPH,
             DMA_PDATAALIGN_HALFWORD, DMA_MDATAALIGN_HALFWORD, DMA_MINC_ENABLE,
             DMA_PINC_DISABLE}};
TIM_HandleTypeDef htim2 = {.Instance = &fake_tim2,
                           .hdma = {[TIM_DMA_ID_CC2] = &led_dma}};
static uint32_t led_started;
static unsigned led_frames;
static bool led_active;
static uint32_t ms = 100, registers[2][128], pwm_started;
static uint8_t pending_tmc[2], controller_mode[2];
/* Independent reported velocity: a mode acknowledgement alone is not a stop. */
static float controller_velocity[2];
static uint16_t pending_as[2], sensor_raw[2];
static unsigned tx_motor, tx_host, pwm_starts, magnet_writes, oled_rows;
static unsigned free_tx = 1, spi_delay, oled_delay;
static bool spi_fail;
static uint32_t bus_off;
static uint16_t target_raw[2];
static unsigned fail_spi_job = 99, spi_calls[4], position_writes[2], tmc_writes;
static uint8_t replies[1024][64];
static unsigned reply_count;
#if APP_HOST_UART
static UART_HandleTypeDef fake_uart;
static uint8_t uart_input[64];
static bool uart_pending, uart_initialized;
static bool uart_loss_during_spi;
static uint32_t uart_errors;
static unsigned uart_tx;
UART_HandleTypeDef *board_uart_handle(void) { return &fake_uart; }
bool host_uart_init(UART_HandleTypeDef *uart) {
  uart_initialized = uart == &fake_uart;
  return uart_initialized;
}
bool host_uart_receive(uint8_t frame[64]) {
  if (!uart_pending || uart_errors)
    return false;
  memcpy(frame, uart_input, 64);
  uart_pending = false;
  return true;
}
HAL_StatusTypeDef host_uart_try_send(const uint8_t frame[64]) {
  assert(uart_initialized && reply_count < 1024);
  memcpy(replies[reply_count++], frame, 64);
  ++uart_tx;
  return HAL_OK;
}
uint32_t host_uart_take_errors(void) {
  uint32_t errors = uart_errors;
  uart_errors = 0;
  return errors;
}
bool host_uart_healthy(void) { return uart_initialized; }
#endif
typedef struct {
  uint32_t start, count, period, first, emitted;
  int dir;
  unsigned stage;
  bool home, complete, stopped;
  int64_t committed;
} burst_t;
static burst_t bursts[256];
static unsigned burst_count;
static int64_t plant_steps = 10, home_origin;
static bool ledger_homed;
static unsigned ledger_checks, moving_ledger_checks, partial_stops,
    magnet_on_writes, magnet_off_writes;
static bool startup_retry;
static unsigned fixture_bursts;
static uint32_t magnet_time[32];
static int64_t magnet_height[32];
static bool magnet_value[32];
static void pulse_model(void);
static int64_t rotation_steps = 5, rotation_origin;
static unsigned rotation_edges, rotation_checks;
static bool rotation_homed, drop_motor_feedback, fixture_ready_only;
static unsigned drop_motor_mask;
static void rotation_model(void);
#define SYSTEM_COMPONENTS                                                      \
  (COMPONENT_ARM | COMPONENT_HOST | COMPONENT_ROTATION | COMPONENT_HALL_EF |   \
   COMPONENT_BUTTON1 | COMPONENT_BUTTON2 | COMPONENT_ROTARY |                  \
   COMPONENT_OLED0 | COMPONENT_OLED1 | COMPONENT_OLED2 | COMPONENT_LED_STRIP)

typedef struct {
  FDCAN_RxHeaderTypeDef h;
  uint8_t data[64];
} packet_t;
static packet_t incoming[2][64];
static unsigned rx_n[2], rx_at[2];
uint32_t HAL_GetTick(void) {
  /* Synthetic RNG produces distinct data on successive ready observations.
   * This models the boot API only and makes no entropy claim. */
  if (fake_rng.CR & RNG_CR_RNGEN)
    ++fake_rng.DR;
  return ms;
}
void HAL_Delay(uint32_t d) { ms += d; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 170000000U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 170000000U; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState v) {
  if (p == ELECTRO_MAGNET_TOGGLE_GPIO_Port &&
      pin == ELECTRO_MAGNET_TOGGLE_Pin) {
    assert(magnet_writes < 32);
    magnet_time[magnet_writes] = ms;
    magnet_height[magnet_writes] = plant_steps;
    magnet_value[magnet_writes] = v == GPIO_PIN_SET;
    ++magnet_writes;
    if (v == GPIO_PIN_SET)
      ++magnet_on_writes;
    else
      ++magnet_off_writes;
  }
  if (v)
    p->odr |= pin;
  else
    p->odr &= ~pin;
}
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g) {
  (void)p;
  (void)g;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin) {
  return p->idr & pin ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
int HAL_SPI_GetState(SPI_HandleTypeDef *s) {
  (void)s;
  return HAL_SPI_STATE_READY;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *s, uint8_t *tx,
                                          uint8_t *rx, uint16_t n,
                                          uint32_t timeout) {
  assert(timeout == 2);
  ms += spi_delay;
  unsigned driver = 0;
  if (s == &hspi3) {
    bool z_selected = !(CS_J2_SETUP_GPIO_Port->odr & CS_J2_SETUP_Pin);
    bool r_selected = !(STEP_EF_CS_GPIO_Port->odr & STEP_EF_CS_Pin);
    assert(z_selected != r_selected);
    driver = r_selected ? 1 : 0;
  }
  unsigned job = s == &hspi3                        ? 2 + driver
                 : (GPIOC->odr & CS_J0_ENCODER_Pin) ? 1
                                                    : 0;
  ++spi_calls[job];
#if APP_HOST_UART
  if (uart_loss_during_spi) {
    /* Interrupt loss after the host poll, just before the dwell deadline.
     * Advancing the artificial clock models preemption inside this SPI call;
     * it remains within the runtime's 20 ms foreground budget. */
    assert(arm.sequence.stage == SEQ_PICK_DWELL);
    uint32_t elapsed = ms - arm.sequence.stage_ms;
    assert(elapsed < arm.sequence.config.pickup_dwell_ms);
    ms += arm.sequence.config.pickup_dwell_ms - elapsed;
    uart_loss_during_spi = false;
    uart_errors |= HOST_UART_RX_OVERFLOW;
  }
#endif
  if (spi_fail || job == fail_spi_job)
    return HAL_TIMEOUT;
  if (s == &hspi3) {
    assert(n == 5);
    uint32_t value = registers[driver][pending_tmc[driver]];
    uint8_t reg = tx[0] & 0x7f;
    if (tx[0] & 0x80) {
      ++tmc_writes;
      uint32_t v = ((uint32_t)tx[1] << 24) | ((uint32_t)tx[2] << 16) |
                   ((uint32_t)tx[3] << 8) | tx[4];
      if (reg == TMC2240_GSTAT)
        registers[driver][reg] &= ~v;
      else
        registers[driver][reg] = v;
    }
    pending_tmc[driver] = reg;
    rx[0] = 0;
    rx[1] = value >> 24;
    rx[2] = value >> 16;
    rx[3] = value >> 8;
    rx[4] = value;
  } else {
    assert(s == &hspi2 && n == 1);
    unsigned i = (GPIOC->odr & CS_J0_ENCODER_Pin) ? 1 : 0;
    uint16_t value = pending_as[i] == 0x3fff   ? sensor_raw[i]
                     : pending_as[i] == 0x3ffd ? 0x100
                                               : 0;
    if (!as5048a_even_parity(value))
      value |= 0x8000;
    memcpy(rx, &value, 2);
    memcpy(&pending_as[i], tx, 2);
    pending_as[i] &= 0x3fff;
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t, uint32_t c) {
  (void)c;
  pulse_model();
  if (burst_count) {
    burst_t *b = &bursts[burst_count - 1];
    if (!b->stopped && !b->complete) {
      b->stopped = true;
      if (b->emitted && b->emitted < b->count)
        ++partial_stops;
    }
  }
  t->Instance->CR1 &= ~TIM_CR1_CEN;
  t->Instance->BDTR &= ~TIM_BDTR_MOE;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t c) {
  (void)c;
  assert(burst_count < 256);
  assert((t->Instance->CCMR1 & TIM_CCMR1_OC1M) == TIM_OCMODE_PWM2);
  assert(t->Instance->CR1 & TIM_CR1_OPM);
  assert(!(t->Instance->CR1 & (TIM_CR1_DIR | TIM_CR1_CMS)));
  assert(!(t->Instance->CCER & TIM_CCER_CC1P));
  ++pwm_starts;
  pwm_started = ms;
  burst_t *b = &bursts[burst_count++];
  *b = (burst_t){.start = ms,
                 .count = t->Instance->RCR + 1,
                 .period = t->Instance->ARR + 1,
                 .first = t->Instance->CCR1,
                 .dir = (DIR_J2_GPIO_Port->odr & DIR_J2_Pin) ? 1 : -1,
                 .stage = arm.sequence.stage,
                 .home = arm.ef->phase == EF_HOME_SETUP,
                 .committed = arm.ef->position_steps};
  assert(b->count == arm.ef->pulses && b->count > 0 && b->count <= 65536);
  t->Instance->CR1 |= TIM_CR1_CEN;
  t->Instance->BDTR |= TIM_BDTR_MOE;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *t, uint32_t c,
                                        const uint32_t *words, uint16_t count) {
  assert(t == &htim2 && c == TIM_CHANNEL_2 && count == LED_STRIP_FRAME_SLOTS &&
         !led_active);
  const uint16_t *frame = (const uint16_t *)words;
  assert(frame[0] == 0 && frame[1] == 0);
  for (unsigned i = 2; i < count - LED_STRIP_RESET_SLOTS; ++i)
    assert(frame[i] == LED_STRIP_ZERO_HIGH_TICKS ||
           frame[i] == LED_STRIP_ONE_HIGH_TICKS);
  for (unsigned i = count - LED_STRIP_RESET_SLOTS; i < count; ++i)
    assert(frame[i] == 0);
  led_active = true;
  led_started = ms;
  ++led_frames;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop_DMA(TIM_HandleTypeDef *t, uint32_t c) {
  assert(t == &htim2 && c == TIM_CHANNEL_2);
  led_active = false;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *t, uint32_t e) {
  (void)e;
  t->Instance->SR |= TIM_FLAG_UPDATE;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t, uint32_t c) {
  (void)t;
  (void)c;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *t, uint32_t c) {
  (void)t;
  (void)c;
  return HAL_OK;
}
void board_status_led_off(void) {}
void board_status_led_toggle(void) {}
void BSP_LED_Off(unsigned i) { (void)i; }
void BSP_LED_Toggle(unsigned i) { (void)i; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *a,
                                         FDCAN_FilterTypeDef *b) {
  (void)a;
  (void)b;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *a,
                                               uint32_t b, uint32_t c,
                                               uint32_t d, uint32_t e) {
  (void)a;
  (void)b;
  (void)c;
  (void)d;
  (void)e;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *a,
                                                  uint32_t b, uint32_t c) {
  (void)a;
  (void)b;
  (void)c;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *a,
                                                      uint32_t b, uint32_t c) {
  (void)a;
  (void)b;
  (void)c;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *a) {
  (void)a;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *a) {
  (void)a;
  return HAL_OK;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *a, uint32_t f) {
  (void)a;
  return rx_n[f] - rx_at[f];
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *a, uint32_t f,
                                         FDCAN_RxHeaderTypeDef *h, uint8_t *d) {
  (void)a;
  assert(rx_at[f] < rx_n[f]);
  packet_t *p = &incoming[f][rx_at[f]++];
  *h = p->h;
  memcpy(d, p->data, 64);
  return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *a) {
  (void)a;
  return free_tx;
}
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *a,
                                              FDCAN_ProtocolStatusTypeDef *p) {
  (void)a;
  p->BusOff = bus_off;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *a,
                                                FDCAN_TxHeaderTypeDef *h,
                                                uint8_t *d) {
  assert(a == &hfdcan1);
  if (!free_tx)
    return HAL_ERROR;
  if (h->IdType == FDCAN_STANDARD_ID) {
    assert(h->Identifier == HP_REPLY_CAN_ID &&
           h->DataLength == FDCAN_DLC_BYTES_64);
    assert(reply_count < 1024);
    memcpy(replies[reply_count++], d, 64);
    ++tx_host;
    return HAL_OK;
  }
  assert(h->IdType == FDCAN_EXTENDED_ID);
  ++tx_motor;
  static const unsigned lengths[] = {0, 1,  2,  3,  4,  5,  6,  7,
                                     8, 12, 16, 20, 24, 32, 48, 64};
  assert(h->DataLength < 16);
  unsigned length = lengths[h->DataLength];
  /* Actual command builders put write-int8 MODE first; queries have no mode
   * write. */
  if (length >= 3 && d[0] == 1 && d[1] == 0) {
    unsigned axis = moteus_get_dest_id(h->Identifier) - 1;
    assert(axis < 2);
    controller_mode[axis] = d[2];
    /* Parse emitted write blocks, independent of QDD target state. The
     * artificial plant supplies exact-grid position after accepted TX. */
    for (unsigned at = 3; at < length && d[at] < 0x10;) {
      unsigned op = d[at++], res = (op >> 2) & 3, count = op & 3;
      if (!count)
        count = d[at++];
      unsigned reg = d[at++];
      const unsigned size[] = {1, 2, 4, 4};
      assert(at + count * size[res] <= length);
      for (unsigned k = 0; k < count; ++k, at += size[res])
        if (reg + k == MOTEUS_REG_POSITION) {
          assert(res == 3);
          float rev;
          memcpy(&rev, d + at, 4);
          assert(isfinite(rev));
          long raw = lroundf(rev * 16384);
          assert(raw >= 0 && raw < 16384);
          target_raw[axis] = (uint16_t)raw;
          ++position_writes[axis];
        }
    }
  }
  return HAL_OK;
}
OledStatus oled_init_mask(OledBank *b, const OledConfig *c, uint8_t m) {
  (void)c;
  b->ready = true;
  b->selected_mask = m;
  return OLED_OK;
}
OledStatus oled_text(OledBank *b, OledId i, uint16_t x, uint16_t y,
                     const char *s) {
  (void)b;
  (void)i;
  (void)x;
  (void)y;
  (void)s;
  return OLED_OK;
}
OledStatus oled_clear(OledBank *b, OledId i) {
  (void)b;
  (void)i;
  return OLED_OK;
}
OledStatus oled_refresh_row(OledBank *b, OledId i, uint8_t r) {
  (void)b;
  (void)i;
  (void)r;
  ++oled_rows;
  ms += oled_delay;
  return OLED_OK;
}
void board_config_load(board_config_t *c) {
  memset(c, 0, sizeof(*c));
  c->wiring_confirmed = c->stop_plan_confirmed = c->magnet_confirmed = true;
  c->magnet_active = GPIO_PIN_SET;
  c->production_mask = SYSTEM_COMPONENTS;
  c->sequence = (sequence_config_t){true, 50, 20, 20, 10000};
  for (unsigned i = 0; i < 2; ++i) {
    c->motor_id[i] = i + 1;
    c->joint[i] = (qdd_config_t){.confirmed = true,
                                 .motor_rev_per_joint_rev = 1,
                                 .motor_zero_rev = 0,
                                 .direction = 1,
                                 .min_rad = -1,
                                 .max_rad = 1,
                                 .max_velocity_rad_s = .2f,
                                 .max_accel_rad_s2 = .1f,
                                 .max_torque_nm = .3f,
                                 .position_tolerance_rad = .0008f,
                                 .velocity_tolerance_rad_s = .01f,
                                 .feedback_agreement_rad = .05f,
                                 .watchdog_s = .2f,
                                 .command_period_ms = 10,
                                 .feedback_timeout_ms = 60,
                                 .motion_timeout_ms = 500,
                                 .settle_samples = 3,
                                 .stop_policy = review_policy};
    c->encoder[i] = (as5048a_calibration_t){.valid = true,
                                            .direction = 1,
                                            .min_joint_rev = -.16f,
                                            .max_joint_rev = .16f};
  }
  c->z = (ef_config_t){.valid = true,
                       .homing_valid = true,
                       .tmc_valid = true,
                       .stop_hold_confirmed = true,
                       .steps_per_mm = 1,
                       .min_mm = 0,
                       .max_mm = 80,
                       .timer_tick_hz = 1000000,
                       .pulse_hz = 1000,
                       .move_timeout_ms = 1000,
                       .positive_dir_level = GPIO_PIN_SET,
                       .enable_active_level = GPIO_PIN_RESET,
                       .home_mm = 0,
                       .home_search_mm = 50,
                       .home_direction = -1,
                       .hall_active_level = GPIO_PIN_SET,
                       .home_pulse_hz = 500,
                       .home_timeout_ms = 1000,
                       .hall_debounce_ms = 5,
                       .tmc_global_scaler = 148,
                       .tmc_ihold_irun = 0x1f1f,
                       .tmc_chopconf = 0x04000005};
  c->rotation = (rotation_config_t){.valid = true,
                                    .homing_valid = true,
                                    .tmc_valid = true,
                                    .stop_hold_confirmed = true,
                                    .steps_per_degree = 1,
                                    .min_deg = 0,
                                    .max_deg = 80,
                                    .timer_tick_hz = 1000000,
                                    .pulse_hz = 1000,
                                    .move_timeout_ms = 1000,
                                    .positive_dir_level = GPIO_PIN_SET,
                                    .enable_active_level = GPIO_PIN_RESET,
                                    .home_deg = 0,
                                    .home_search_deg = 50,
                                    .home_direction = -1,
                                    .hall_active_level = GPIO_PIN_SET,
                                    .home_pulse_hz = 500,
                                    .home_timeout_ms = 1000,
                                    .hall_debounce_ms = 5,
                                    .tmc_global_scaler = 149,
                                    .tmc_ihold_irun = 0x1f1f,
                                    .tmc_chopconf = 0x04000005};
}
static void enqueue_motor(unsigned axis, uint8_t mode, uint8_t fault) {
  assert(rx_n[0] < 64);
  packet_t *p = &incoming[0][rx_n[0]++];
  memset(p, 0, sizeof(*p));
  p->h = (FDCAN_RxHeaderTypeDef){.Identifier = (axis + 1) << 8,
                                 .FDFormat = FDCAN_FD_CAN,
                                 .DataLength = 10};
  uint8_t head[] = {0x21, 0, mode, 0x2e, 1};
  memcpy(p->data, head, 5);
  moteus_encode_value((float)sensor_raw[axis] / 16384, 1, MOTEUS_RES_FLOAT,
                      p->data + 5);
  moteus_encode_value(controller_velocity[axis], 1, MOTEUS_RES_FLOAT,
                      p->data + 9);
  p->data[13] = 0x21;
  p->data[14] = 15;
  p->data[15] = fault;
}
static void fresh_motor_queue(void) {
  assert(rx_at[0] == rx_n[0]);
  rx_at[0] = rx_n[0] = 0;
}

/* The timer adapter is an edge-count model for the configured PWM2/OPM/RCR
 * registers, not an STM32 electrical simulator or a physical Z measurement. */
static void pulse_model(void) {
  if (!burst_count)
    return;
  burst_t *b = &bursts[burst_count - 1];
  if (b->stopped || b->complete)
    return;
  uint64_t ticks =
      (uint64_t)(uint32_t)(ms - b->start) * arm.ef->config.timer_tick_hz / 1000;
  uint64_t count = ticks < b->first ? 0 : 1 + (ticks - b->first) / b->period;
  if (count > b->count)
    count = b->count;
  assert(count >= b->emitted);
  plant_steps += (int64_t)(count - b->emitted) * b->dir;
  b->emitted = (uint32_t)count;
  if (ticks >= (uint64_t)b->count * b->period) {
    assert(b->emitted == b->count);
    b->complete = true;
    fake_tim.CR1 &= ~TIM_CR1_CEN;
    fake_tim.SR |= TIM_FLAG_UPDATE;
  }
}
/* TIM3 runs one PWM2 pulse per OPM launch. The real rotation ISR decides
 * whether to rearm. This model never fabricates driver completion flags. */
static void rotation_model(void) {
  TIM_TypeDef *t = TIM3;
  if (t->CR1 & TIM_CR1_CEN) {
    assert(t->CR1 & TIM_CR1_OPM);
    assert((t->CCMR1 & TIM_CCMR1_OC2M) == (TIM_OCMODE_PWM2 << 8));
    assert(t->CCER & TIM_CCER_CC2E);
    uint32_t before = t->CNT, after = before + 1000, period = t->ARR + 1;
    if (after > period)
      after = period;
    if (before < t->CCR2 && after >= t->CCR2) {
      rotation_steps += (STEP_EF_DIR_GPIO_Port->odr & STEP_EF_DIR_Pin) ? 1 : -1;
      ++rotation_edges;
    }
    t->CNT = after;
    if (after == period) {
      t->CR1 &= ~TIM_CR1_CEN;
      t->CNT = 0;
      t->SR |= TIM_FLAG_UPDATE;
    }
  }
  if (rotation_steps <= 0)
    EF_HALL_GPIO_Port->idr |= EF_HALL_Pin;
  else
    EF_HALL_GPIO_Port->idr &= ~EF_HALL_Pin;
  if ((t->SR & TIM_FLAG_UPDATE) && (t->DIER & TIM_DIER_UIE) && !fake_primask)
    rotation_timer_irq();
}
static void step(void) {
  ++ms;
  fake_dwt.CYCCNT += SystemCoreClock / 1000;
  pulse_model();
  rotation_model();
  if (plant_steps <= 0)
    J2_HALL_GPIO_Port->idr |= J2_HALL_Pin;
  else
    J2_HALL_GPIO_Port->idr &= ~J2_HALL_Pin;
  for (unsigned i = 0; i < 2; ++i)
    sensor_raw[i] = target_raw[i];
  fresh_motor_queue();
  if (!drop_motor_feedback)
    for (unsigned i = 0; i < 2; ++i)
      if (!(drop_motor_mask & (1U << i)))
        enqueue_motor(i, controller_mode[i], 0);
  app_inputs_sample_1ms();
  if (led_active && (uint32_t)(ms - led_started) >= 4) {
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_2;
    HAL_TIM_PWM_PulseFinishedCallback(&htim2);
  }
  app_tick();
  if (arm.rotation && arm.rotation->position_valid) {
    if (!rotation_homed) {
      assert(arm.rotation->position_steps == 0);
      rotation_origin = rotation_steps;
      rotation_homed = true;
    }
    if (arm.rotation->phase == ROTATION_IDLE ||
        arm.rotation->phase == ROTATION_SETUP) {
      assert(arm.rotation->position_steps == rotation_steps - rotation_origin);
      ++rotation_checks;
    }
  }
  if (arm.ef->position_valid) {
    if (!ledger_homed) {
      assert(arm.ef->position_steps == 0);
      home_origin = plant_steps;
      ledger_homed = true;
    }
    if (arm.ef->phase == EF_IDLE || arm.ef->phase == EF_SETUP) {
      assert(arm.ef->position_steps == plant_steps - home_origin);
      ++ledger_checks;
    }
    if (arm.ef->phase == EF_MOVING) {
      burst_t *b = &bursts[burst_count - 1];
      assert(!b->home && !b->complete);
      assert(arm.ef->position_steps == b->committed);
      assert(plant_steps - home_origin ==
             b->committed + (int64_t)b->emitted * b->dir);
      ++moving_ledger_checks;
    }
  }
}
static void steps(unsigned n) {
  while (n--)
    step();
}
static uint32_t u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}
static hp_reply_t decode_reply(const uint8_t *p) {
  assert(p[0] == 'S' && p[1] == 'C' && p[2] == 2 && p[12] == 40 &&
         u32(p + 56) == hp_crc32(p, 56));
  hp_reply_t r = {.opcode = (hp_opcode_t)(p[3] & 0x7f),
                  .session = u32(p + 4),
                  .id = u32(p + 8),
                  .phase = (hp_phase_t)p[16],
                  .result = (motion_result_t)p[17],
                  .flags = (uint16_t)(p[18] | p[19] << 8),
                  .boot_token = u32(p + 20),
                  .active_id = u32(p + 24),
                  .detail = u32(p + 28)};
  memcpy(r.value, p + 32, sizeof r.value);
  return r;
}
static uint32_t next_id = 1, last_request_arg, session_id = 10;
static hp_command_t command(hp_opcode_t op, uint32_t arg) {
  bool readonly = op == HP_STATUS || op == HP_APP_STATUS;
  return (hp_command_t){.opcode = op,
                        .session = readonly && !APP_ARM_TEST ? 0 : session_id,
                        .id = readonly ? 0 : next_id++,
                        .boot_token = readonly ? 0 : host.boot_token,
                        .arg = arg};
}
static void enqueue_can_request(const hp_command_t *c) {
  assert(rx_at[1] == rx_n[1]);
  rx_n[1] = 1;
  rx_at[1] = 0;
  packet_t *p = &incoming[1][0];
  memset(p, 0, sizeof(*p));
  p->h = (FDCAN_RxHeaderTypeDef){.Identifier = HP_REQUEST_CAN_ID,
                                 .IdType = FDCAN_STANDARD_ID,
                                 .RxFrameType = FDCAN_DATA_FRAME,
                                 .FDFormat = FDCAN_FD_CAN,
                                 .DataLength = 15};
  assert(hp_encode_command(c, p->data));
}
static void enqueue_request(const hp_command_t *c) {
#if APP_HOST_UART
  assert(!uart_pending);
  assert(hp_encode_command(c, uart_input));
  uart_pending = true;
#else
  enqueue_can_request(c);
#endif
}
static hp_reply_t send_request(const hp_command_t *c) {
  last_request_arg = c->arg;
  enqueue_request(c);
  unsigned first = reply_count;
  for (unsigned i = 0; i < 20; ++i) {
    step();
    for (unsigned k = first; k < reply_count; ++k) {
      hp_reply_t r = decode_reply(replies[k]);
      if (r.id == c->id)
        return r;
    }
  }
  assert(!"host reply missing");
  return (hp_reply_t){0};
}
static hp_reply_t simple(hp_opcode_t op, uint32_t arg) {
  hp_command_t c = command(op, arg);
  return send_request(&c);
}
static hp_reply_t wait_complete(uint32_t id, unsigned limit) {
  for (unsigned n = 0; n < limit; ++n) {
    for (unsigned k = 0; k < reply_count; ++k) {
      hp_reply_t r = decode_reply(replies[k]);
      if (r.id == id && r.phase != HP_ACCEPTED)
        return r;
    }
    step();
  }
  fprintf(stderr,
          "wait id=%u active=%u op=%u seq=%u armfault=%u ef=%u j=%u,%u ms=%u\n",
          id, host.active_id, active_op, arm.sequence.stage, arm.fault,
          arm.ef->result, arm.joint[0]->fault, arm.joint[1]->fault, ms);
  assert(!"completion missing");
  return (hp_reply_t){0};
}
static void check_ok(hp_reply_t r) {
  if (r.result != MOTION_OK)
    fprintf(stderr,
            "unexpected op=%u result=%u phase=%u armfault=%u ef=%u ms=%u "
            "game=%u arg=%u\n",
            r.opcode, r.result, r.phase, arm.fault, arm.ef->result, ms,
            game.state, last_request_arg);
  assert(r.result == MOTION_OK);
}
static void boot_fixture(bool connect) {
  GPIOA->odr = GPIOB->odr = GPIOC->odr = UINT16_MAX;
  GPIOB->idr = BUTTON1_Pin | BUTTON2_Pin | ROT_BTN_Pin | ROT_A_Pin | ROT_B_Pin;
  for (unsigned i = 0; i < 2; ++i) {
    registers[i][TMC2240_IOIN] = 0x40000000;
    registers[i][TMC2240_GSTAT] = 0x1d;
  }
  fake_rcc.CRRCR = RCC_CRRCR_HSI48RDY;
  fake_rng.SR = RNG_SR_DRDY;
  fake_rng.DR = 1234;
  app_init();
  assert(ready && host.boot_token && !armed && arm.fault == MOTION_OK);
  assert(arm.ef && !arm.ef->driver_ready && !arm.ef->position_valid &&
         !arm.ef->enabled);
  assert(tx_motor == 0 && pwm_starts == 0 && magnet_writes == 1 &&
         !magnet_on_writes);
  hp_reply_t boot = simple(HP_STATUS, 0);
  check_ok(boot);
  assert(boot.boot_token);
  if (connect)
    check_ok(simple(HP_OPEN_SESSION, boot.boot_token));
  if (APP_DIAGNOSTIC) {
    check_ok(simple(HP_DIAG_SELECT, SYSTEM_COMPONENTS));
    check_ok(simple(HP_DIAG_STAGE, 3));
  }
}
#if APP_ARM_TEST
static void button_level(uint16_t pin, bool pressed) {
  if (pressed)
    GPIOB->idr &= ~pin;
  else
    GPIOB->idr |= pin;
  steps(UI_INPUTS_DEBOUNCE_MS + 3);
}
static unsigned arm_test_readiness(void) {
  hp_reply_t application = simple(HP_APP_STATUS, 0);
  check_ok(application);
  assert((unsigned)application.value[2] & (1U << 7));
  return (unsigned)application.value[2];
}
static void request_arm_test(void) {
  button_level(BUTTON1_Pin, true);
  assert(arm_test_readiness() & (1U << 8));
  button_level(BUTTON1_Pin, false);
}
#endif
static void fixture(void) {
  boot_fixture(true);
#if APP_ARM_TEST
  request_arm_test();
#endif
  if (startup_retry) {
    hp_command_t prepare = command(HP_PREPARE_Z, 0);
    fail_spi_job = 2;
    hp_reply_t r = send_request(&prepare);
    assert(r.phase == HP_REJECTED && r.result == MOTION_COMM);
    assert(!armed && !arm.ef->driver_ready && !arm.ef->position_valid &&
           !arm.ef->enabled && !pwm_starts);
    unsigned writes = tmc_writes;
    fail_spi_job = 99;
    r = send_request(&prepare);
    assert(r.phase == HP_REJECTED && r.result == MOTION_COMM &&
           tmc_writes == writes && !arm.ef->driver_ready);
    /* A rejected identity is terminal. A corrected new identity can prepare. */
  }
  check_ok(simple(HP_PREPARE_Z, 0));
  assert(arm.ef->driver_ready && registers[0][TMC2240_GSTAT] == 0);
  assert(!pwm_starts && !arm.ef->enabled && !armed);
  check_ok(simple(HP_PREPARE_ROTATION, 0));
  assert(arm.rotation->driver_ready && !arm.rotation->enabled);
  assert(registers[0][TMC2240_GLOBAL_SCALER] == 148 &&
         registers[1][TMC2240_GLOBAL_SCALER] == 149);
  steps(25);
  check_ok(simple(HP_REFERENCE, 0));
  check_ok(simple(HP_REFERENCE, 1));
  assert(arm.joint[0]->calibrated && arm.joint[1]->calibrated);
  check_ok(simple(HP_ARM, 10000));
  assert(armed && !pwm_starts);
  hp_command_t home = command(HP_HOME_Z, 0);
  hp_reply_t r = send_request(&home);
  check_ok(r);
  assert(r.phase == HP_ACCEPTED);
  r = wait_complete(home.id, 100);
  check_ok(r);
  assert(r.phase == HP_COMPLETE);
  assert(plant_steps == 0 && home_origin == 0 && ledger_homed &&
         arm.ef->position_valid && arm.ef->position_steps == 0);
  assert(burst_count == 1 && bursts[0].home && bursts[0].emitted == 10 &&
         bursts[0].stopped && !bursts[0].complete);
  assert(arm.ef->enabled && !arm.ef->magnet_on && magnet_writes == 1);
  hp_command_t lift = command(HP_MOVE_Z, 0);
  lift.value[0] = 50;
  check_ok(send_request(&lift));
  check_ok(wait_complete(lift.id, 100));
  home = command(HP_HOME_ROTATION, 0);
  check_ok(send_request(&home));
  check_ok(wait_complete(home.id, 100));
  assert(rotation_steps == 0 && rotation_origin == 0 && rotation_edges == 5 &&
         arm.rotation->position_valid);
  lift = command(HP_MOVE_Z, 0);
  lift.value[0] = 0;
  check_ok(send_request(&lift));
  check_ok(wait_complete(lift.id, 100));
  fixture_bursts = burst_count;
  check_ok(simple(HP_GAME_CONTROL, HP_GAME_SELECT_DIFFICULTY | (2U << 8)));
  check_ok(simple(HP_GAME_CONTROL, HP_GAME_CONFIRM));
  if (!fixture_ready_only)
    check_ok(simple(HP_GAME_CONTROL, HP_GAME_START));
  assert(game.state ==
             (fixture_ready_only ? APP_GAME_READY : APP_GAME_PLAYING) &&
         game.difficulty == 2);
  hp_reply_t application = simple(HP_APP_STATUS, 0);
  check_ok(application);
  assert(application.id == 0 &&
         application.value[0] ==
             (fixture_ready_only ? APP_GAME_READY : APP_GAME_PLAYING) &&
         application.value[1] == 2);
  check_ok(simple(HP_MOVE_LABELS, 12U | (28U << 6)));
  assert(labels_valid && source_square == 12 && destination_square == 28);
  puts("queued "
       "OPEN/PREPARE(two)/REFERENCE(two)/ARM/HOME(two)/DIFFICULTY/CONFIRM/"
       "START complete");
}
static hp_command_t pick_command(void) {
  hp_command_t c = command(HP_PICK_PLACE_ORIENTED, 0);
  const float turn = 6.2831853071795864769f;
  const float t[] = {16 * turn / 16384,
                     32 * turn / 16384,
                     40,
                     64 * turn / 16384,
                     96 * turn / 16384,
                     30,
                     12,
                     25};
  memcpy(c.value, t, sizeof t);
  return c;
}
static void start_pick(hp_command_t *c) {
  *c = pick_command();
  hp_reply_t r = send_request(c);
  check_ok(r);
  assert(r.phase == HP_ACCEPTED);
}
static void reach_stage(unsigned wanted) {
  for (unsigned n = 0; n < 1500 && arm.sequence.stage != wanted; ++n) {
    if (arm.fault != MOTION_OK)
      fprintf(stderr,
              "fault=%u ef=%u joint=%u/%u sequence=%u desired=%u ms=%u\n",
              arm.fault, arm.ef->result, arm.joint[0]->fault,
              arm.joint[1]->fault, arm.sequence.stage, wanted, ms);
    assert(arm.fault == MOTION_OK);
    step();
  }
  assert(arm.sequence.stage == wanted);
}
static void quiet_after_fault(unsigned starts, unsigned magnets) {
  unsigned rotation_before = rotation_edges;
  for (unsigned n = 0; n < 50; ++n) {
    step();
    assert(pwm_starts == starts && magnet_writes == magnets &&
           rotation_edges == rotation_before);
  }
  assert(!armed && !arm.ef->position_valid && !(fake_tim.CR1 & TIM_CR1_CEN) &&
         !(fake_tim.BDTR & TIM_BDTR_MOE));
  assert(!arm.rotation->position_valid && !(TIM3->CR1 & TIM_CR1_CEN));
}
/* Only inspect transmitted replies; an internal state change is not a host ACK.
 */
static void assert_no_terminal_reply(uint32_t id) {
  for (unsigned i = 0; i < reply_count; ++i) {
    hp_reply_t r = decode_reply(replies[i]);
    if (r.id == id)
      assert(r.phase == HP_ACCEPTED);
  }
}
static void paused_driver_fault(unsigned driver, unsigned fault_kind) {
  assert(driver < 2 && fault_kind < 2);
  reach_stage(SEQ_PICK_DWELL);
  hp_command_t pause = command(HP_GAME_CONTROL, HP_GAME_PAUSE);
  check_ok(send_request(&pause));
  check_ok(wait_complete(pause.id, 2100));
  assert(game.state == APP_GAME_PAUSED && !armed &&
         arm.fault == MOTION_CANCELLED);
  assert(arm.ef->enabled && arm.rotation->enabled && arm.ef->magnet_on);
  unsigned z_pulses = pwm_starts, rot_pulses = rotation_edges,
           magnets = magnet_writes;
  uint32_t z_enable = STEP_J2_EN_GPIO_Port->odr & STEP_J2_EN_Pin;
  uint32_t r_enable = STEP_EF_EN_GPIO_Port->odr & STEP_EF_EN_Pin;
  /* Real SPI health service must discover this new fault despite cancellation.
   */
  if (fault_kind)
    fail_spi_job = 2 + driver;
  else
    registers[driver][TMC2240_GSTAT] = TMC2240_DRV_ERR_MASK;
  for (unsigned i = 0; i < 60 && game.state != APP_GAME_FAULT; ++i)
    step();
  assert(game.state == APP_GAME_FAULT && !armed);
  assert(arm.fault == (fault_kind ? MOTION_COMM : MOTION_DEVICE_FAULT));
  assert(arm.ef->magnet_on && !arm.ef->position_valid &&
         !arm.rotation->position_valid);
  assert((STEP_J2_EN_GPIO_Port->odr & STEP_J2_EN_Pin) == z_enable);
  assert((STEP_EF_EN_GPIO_Port->odr & STEP_EF_EN_Pin) == r_enable);
  assert(rotation_edges == rot_pulses);
  quiet_after_fault(z_pulses, magnets);
  /* A completed pause identity stays complete; a new command exposes the fault.
   */
  check_ok(send_request(&pause));
  hp_reply_t status = simple(HP_APP_STATUS, 0);
  check_ok(status);
  assert(status.value[0] == APP_GAME_FAULT);
  assert(simple(HP_GAME_CONTROL, HP_GAME_RESUME).result != MOTION_OK);
}
static void stop_with_ui(hp_opcode_t opcode, bool timeout, bool local_first) {
  reach_stage(SEQ_PICK_DWELL);
  controller_velocity[0] = controller_velocity[1] = 0.02f;
  step();
  hp_command_t stop =
      command(opcode, opcode == HP_GAME_CONTROL ? HP_GAME_PAUSE : 0);
  unsigned magnets = magnet_writes, z_pulses = pwm_starts,
           rot_pulses = rotation_edges;
  uint32_t original_started;
  if (local_first) {
    GPIOB->idr &= ~BUTTON2_Pin;
    steps(UI_INPUTS_DEBOUNCE_MS + 3);
    assert(local_stop_wait && !armed && game.state == APP_GAME_PAUSED);
    original_started = stop_started;
  } else
    original_started = 0;
  hp_reply_t reply = send_request(&stop);
  check_ok(reply);
  assert(reply.phase == HP_ACCEPTED);
  if (!local_first)
    original_started = stop_started;
  assert(stop_started == original_started && host.active_id == stop.id);
  uint32_t axis_started[2] = {arm.joint[0]->stop_started_ms,
                              arm.joint[1]->stop_started_ms};
  GPIOB->idr &= ~BUTTON2_Pin;
  /* Consume a real debounced STOP edge while mode ACKs are fresh, but velocity
   * still fails the measured stationary predicate. The held input adds no edge.
   */
  for (unsigned i = 0; i < 80; ++i) {
    step();
    assert_no_terminal_reply(stop.id);
    assert(host.active_id == stop.id && stop_started == original_started);
    assert(arm.joint[0]->stop_started_ms == axis_started[0]);
    assert(arm.joint[1]->stop_started_ms == axis_started[1]);
    assert(!qdd_stop_confirmed(arm.joint[0], ms) &&
           !qdd_stop_confirmed(arm.joint[1], ms));
  }
  if (timeout) {
    while ((uint32_t)(ms - original_started) < 1999U) {
      step();
      assert_no_terminal_reply(stop.id);
    }
    reply = wait_complete(stop.id, 5);
    assert(reply.result == MOTION_TIMEOUT);
    assert((uint32_t)(ms - original_started) <= 2002U);
  } else {
    controller_velocity[0] = controller_velocity[1] = 0;
    check_ok(wait_complete(stop.id, 20));
    assert(qdd_stop_confirmed(arm.joint[0], ms) &&
           qdd_stop_confirmed(arm.joint[1], ms));
  }
  assert(host.active_id == 0 && rotation_edges == rot_pulses);
  quiet_after_fault(z_pulses, magnets);
}
static void repeated_pause_identity(void) {
  reach_stage(SEQ_PICK_DWELL);
  controller_velocity[0] = controller_velocity[1] = 0.02f;
  step();
  hp_command_t first = command(HP_GAME_CONTROL, HP_GAME_PAUSE);
  hp_reply_t r = send_request(&first);
  check_ok(r);
  assert(r.phase == HP_ACCEPTED);
  steps(25);
  assert_no_terminal_reply(first.id);
  assert(host.active_id == first.id && local_stop_wait);
  uint32_t original_started = stop_started;
  /* A wire retry reuses the identity and is harmless. A second new identity
   * must not steal ownership and leave the first accepted request orphaned. */
  r = send_request(&first);
  assert(r.phase == HP_ACCEPTED && host.active_id == first.id);
  hp_command_t second = command(HP_GAME_CONTROL, HP_GAME_PAUSE);
  r = send_request(&second);
  if (host.active_id != first.id)
    fprintf(stderr,
            "pending PAUSE identity replaced: first=%u second=%u active=%u "
            "phase=%u result=%u\n",
            first.id, second.id, host.active_id, r.phase, r.result);
  assert(host.active_id == first.id && stop_started == original_started);
  assert(r.phase == HP_REJECTED && r.result == MOTION_BUSY);
  assert_no_terminal_reply(first.id);
  controller_velocity[0] = controller_velocity[1] = 0;
  check_ok(wait_complete(first.id, 20));
  r = send_request(&first);
  assert(r.phase == HP_COMPLETE && r.result == MOTION_OK);
}
static void passive_can_readiness(unsigned axis) {
  assert(axis < 2 && game.state == APP_GAME_READY &&
         game.environment.referenced);
  for (unsigned i = 0; i < 2; ++i) {
    assert(arm.joint[i]->calibrated && !arm.joint[i]->holding &&
           !arm.joint[i]->is_busy);
    assert(!arm.joint[i]->stop_required &&
           qdd_status(arm.joint[i], ms) == MOTION_OK);
  }
  unsigned z_starts = pwm_starts, rot_edges = rotation_edges,
           magnets = magnet_writes;
  unsigned motor_writes[2] = {position_writes[0], position_writes[1]};
  uint32_t old_rx = arm.joint[axis]->motor->rx_count;
  drop_motor_mask = 1U << axis;
  steps(arm.joint[axis]->config.feedback_timeout_ms + 10U);
  /* CAN expires independently of a continuously sampled, valid AS5048A. */
  assert(arm.joint[axis]->motor->rx_count == old_rx);
  assert(qdd_status(arm.joint[axis], ms) == MOTION_STALE);
  assert(qdd_status(arm.joint[1 - axis], ms) == MOTION_OK);
  assert(arm.joint[axis]->calibrated && arm.joint[axis]->output_valid);
  assert((uint32_t)(ms - arm.joint[axis]->output_ms) <
         SCARA_ENCODER_POLL_MS + 2U);
  assert(arm.fault == MOTION_OK && game.state == APP_GAME_SETUP &&
         !game.environment.referenced);
  hp_reply_t status = simple(HP_APP_STATUS, 0);
  check_ok(status);
  assert(status.value[0] == APP_GAME_SETUP &&
         !((uint32_t)status.value[2] & 4U));
  assert(simple(HP_GAME_CONTROL, HP_GAME_START).result != MOTION_OK);
  assert(position_writes[0] == motor_writes[0] &&
         position_writes[1] == motor_writes[1]);
  assert(pwm_starts == z_starts && rotation_edges == rot_edges &&
         magnet_writes == magnets);
  drop_motor_mask = 0;
  steps(25);
  assert(game.state == APP_GAME_DIFFICULTY && game.environment.referenced);
  status = simple(HP_APP_STATUS, 0);
  check_ok(status);
  assert(status.value[0] == APP_GAME_DIFFICULTY &&
         ((uint32_t)status.value[2] & 4U));
  assert(position_writes[0] == motor_writes[0] &&
         position_writes[1] == motor_writes[1]);
  assert(pwm_starts == z_starts && rotation_edges == rot_edges &&
         magnet_writes == magnets);
  puts("passive CAN loss removes READY despite fresh AS5048A; restored CAN "
       "requires confirmation");
}
#if APP_ARM_TEST
static void assert_setup_denied(void) {
  unsigned starts = pwm_starts, writes = tmc_writes, magnets = magnet_writes;
  const hp_opcode_t blocked[] = {HP_PREPARE_Z, HP_PREPARE_ROTATION,
                                HP_REFERENCE, HP_ARM, HP_HOME_Z,
                                HP_HOME_ROTATION};
  for (unsigned i = 0; i < sizeof blocked / sizeof blocked[0]; ++i) {
    hp_reply_t r = simple(blocked[i], blocked[i] == HP_ARM ? 10000 : 0);
    assert(r.phase == HP_REJECTED && r.result != MOTION_OK);
  }
  hp_reply_t r = simple(HP_GAME_CONTROL, HP_GAME_START);
  assert(r.phase == HP_REJECTED && r.result != MOTION_OK);
  assert(!armed && starts == pwm_starts && writes == tmc_writes &&
         magnets == magnet_writes);
}
static bool arm_test_boot_case(const char *name) {
  bool no_button = !strcmp(name, "arm-no-button");
  bool preconnect = !strcmp(name, "arm-preconnect");
  bool stale = !strcmp(name, "arm-stale-button");
  bool foreign = !strcmp(name, "arm-foreign-status");
  bool replace = !strcmp(name, "arm-new-session");
  bool stop_priority = !strcmp(name, "arm-stop-priority");
  if (!no_button && !preconnect && !stale && !foreign && !replace &&
      !stop_priority)
    return false;
  boot_fixture(!preconnect);
  if (preconnect) {
    button_level(BUTTON1_Pin, true);
    check_ok(simple(HP_OPEN_SESSION, host.boot_token));
    steps(30); /* A held pre-session button is not a new request. */
    assert(!(arm_test_readiness() & (1U << 8)));
    assert_setup_denied();
    button_level(BUTTON1_Pin, false);
    request_arm_test();
  } else if (stop_priority) {
    GPIOB->idr &= ~(BUTTON1_Pin | BUTTON2_Pin);
    steps(UI_INPUTS_DEBOUNCE_MS + 3);
    assert(!(arm_test_readiness() & (1U << 8)));
    assert_setup_denied();
  } else if (!no_button) {
    request_arm_test();
    if (stale) {
      steps(1001);
    } else if (foreign) {
      for (unsigned i = 0; i < 4; ++i) {
        steps(300);
        hp_command_t status = command(HP_APP_STATUS, 0);
        status.session = 999;
        check_ok(send_request(&status));
      }
    } else {
      session_id = 11;
      next_id = 1; /* New protocol sessions begin at identity one. */
      check_ok(simple(HP_OPEN_SESSION, host.boot_token));
      assert(host.session == session_id);
    }
    assert(!(arm_test_readiness() & (1U << 8)));
    assert_setup_denied();
  } else {
    assert(!(arm_test_readiness() & (1U << 8)));
    assert_setup_denied();
  }
  assert(!armed && !pwm_starts && !rotation_edges && !magnet_on_writes &&
         !arm.ef->driver_ready && !arm.rotation->driver_ready);
  return true;
}
static void arm_test_idle_stop(void) {
  assert(game.state == APP_GAME_PLAYING && (arm_test_readiness() & (1U << 8)));
  hp_command_t stop = command(HP_STOP, 0);
  check_ok(send_request(&stop));
  check_ok(wait_complete(stop.id, 2100));
  assert(!(arm_test_readiness() & (1U << 8)) && !armed);
  unsigned starts = pwm_starts, magnets = magnet_writes;
  button_level(BUTTON1_Pin, true);
  steps(50); /* Holding/repressing in FAULT cannot restart setup. */
  assert(!(arm_test_readiness() & (1U << 8)));
  assert_setup_denied();
  quiet_after_fault(starts, magnets);
}
static void arm_test_lease(void) {
  check_ok(simple(HP_ARM, 25));
  steps(40);
  assert(!armed && arm.fault == MOTION_TIMEOUT && game.state == APP_GAME_FAULT);
  assert(!(arm_test_readiness() & (1U << 8)));
  assert_setup_denied();
  quiet_after_fault(pwm_starts, magnet_writes);
}
#if APP_HOST_UART
static void arm_test_can_isolation(void) {
  hp_command_t pick;
  start_pick(&pick);
  reach_stage(SEQ_PICK_DWELL);
  uint32_t active = host.active_id, previous_session = host.session;
  /* A duplicate identity must also be blocked before protocol history can
   * bypass dispatch. Unowned reads cannot redirect asynchronous completion. */
  hp_command_t attempts[] = {pick, command(HP_STATUS, 0), command(HP_STOP, 0),
                            command(HP_OPEN_SESSION, host.boot_token)};
  attempts[3].session = 999;
  for (unsigned i = 0; i < sizeof attempts / sizeof attempts[0]; ++i) {
    unsigned replies_before = reply_count;
    enqueue_can_request(&attempts[i]);
    step();
    assert(reply_count == replies_before && host.session == previous_session &&
           host.active_id == active && armed && tx_host == 0);
  }
  check_ok(wait_complete(pick.id, 1500));
  assert(game.state == APP_GAME_PLAYING && uart_tx && tx_host == 0 &&
         (arm_test_readiness() & (1U << 8)));
}
static void arm_test_serial_loss(bool during_spi) {
  hp_command_t pick;
  start_pick(&pick);
  reach_stage(SEQ_PICK_DWELL);
  unsigned magnets = magnet_writes;
  unsigned starts = pwm_starts;
  if (during_spi) {
    uart_loss_during_spi = true;
    for (unsigned n = 0; n < 10 && uart_loss_during_spi; ++n)
      step();
    assert(!uart_loss_during_spi);
    /* The lift becoming due during SPI must never be dispatched. */
    assert(pwm_starts == starts && arm.ef->phase != EF_SETUP);
  } else {
    uart_errors = HOST_UART_RX_OVERFLOW;
    step();
  }
  assert(!armed && arm.fault == MOTION_COMM && game.state == APP_GAME_FAULT &&
         arm.ef->magnet_on);
  hp_reply_t r = wait_complete(pick.id, 20);
  assert(r.result == MOTION_COMM);
  assert(!(arm_test_readiness() & (1U << 8)));
  assert_setup_denied();
  quiet_after_fault(pwm_starts, magnets);
}
#endif
#endif
static void report(void) {
  for (unsigned i = 0; i < burst_count; ++i) {
    burst_t *b = &bursts[i];
    printf("burst %u stage=%u home=%u dir=%d requested=%u emitted=%u "
           "complete=%u stopped=%u\n",
           i, b->stage, b->home, b->dir, b->count, b->emitted, b->complete,
           b->stopped);
  }
  for (unsigned i = 0; i < magnet_writes; ++i)
    printf("magnet %u at=%u plant_count=%" PRId64 " value=%u\n", i,
           magnet_time[i], magnet_height[i], magnet_value[i]);
  printf("rotation_edges=%u rotation_checks=%u led_frames=%u oled_rows=%u\n",
         rotation_edges, rotation_checks, led_frames, oled_rows);
  printf("PASS: diag=%u arm_test=%u uart=%u policy=%u ledger_checks=%u moving_checks=%u "
         "partial_stops=%u plant_steps=%" PRId64 " committed=%" PRId64
         " valid=%u spi=%u,%u,%u motor_writes=%u,%u\n",
         APP_DIAGNOSTIC, APP_ARM_TEST, APP_HOST_UART, review_policy,
         ledger_checks, moving_ledger_checks,
         partial_stops, plant_steps, arm.ef->position_steps,
         arm.ef->position_valid, spi_calls[0], spi_calls[1], spi_calls[2],
         position_writes[0], position_writes[1]);
}
int main(int argc, char **argv) {
  assert(argc >= 2);
#if APP_ARM_TEST
  if (arm_test_boot_case(argv[1])) {
    report();
    return 0;
  }
#endif
  if (argc > 3)
    review_policy = (qdd_stop_policy_t)atoi(argv[3]);
  if (strcmp(argv[1], "wrap") == 0)
    ms = UINT32_MAX - 100;
  startup_retry = !strcmp(argv[1], "prepare-retry");
  fixture_ready_only = !strcmp(argv[1], "passive-can-readiness");
  fixture();
#if APP_ARM_TEST
  if (!strcmp(argv[1], "arm-idle-stop")) {
    arm_test_idle_stop();
    report();
    return 0;
  }
  if (!strcmp(argv[1], "arm-lease")) {
    arm_test_lease();
    report();
    return 0;
  }
#if APP_HOST_UART
  if (!strcmp(argv[1], "arm-can-isolation")) {
    arm_test_can_isolation();
    report();
    return 0;
  }
  if (!strcmp(argv[1], "arm-serial-loss") || !strcmp(argv[1], "arm-spi-serial-loss")) {
    arm_test_serial_loss(!strcmp(argv[1], "arm-spi-serial-loss"));
    report();
    return 0;
  }
#endif
#endif
  if (fixture_ready_only) {
    assert(argc >= 3);
    passive_can_readiness((unsigned)atoi(argv[2]));
    report();
    return 0;
  }
  hp_command_t pick;
  start_pick(&pick);
  if (!strcmp(argv[1], "healthy") || !strcmp(argv[1], "wrap") ||
      !strcmp(argv[1], "retry") || startup_retry) {
    if (!strcmp(argv[1], "retry")) {
      unsigned starts = pwm_starts, magnets = magnet_writes;
      hp_reply_t r = send_request(&pick);
      assert(r.phase == HP_ACCEPTED && r.result == MOTION_OK &&
             pwm_starts <= starts + 1 && magnet_writes == magnets);
      assert(host.duplicate_count == 1);
    }
    hp_reply_t r = wait_complete(pick.id, 1500);
    check_ok(r);
    assert(arm.sequence.stage == SEQ_COMPLETE && arm.ef->position_steps == 50 &&
           plant_steps == 50 && arm.ef->position_valid);
    assert(burst_count == fixture_bursts + 5 && magnet_writes == 3 &&
           magnet_on_writes == 1 && magnet_off_writes == 2);
    const uint32_t counts[] = {50, 10, 10, 20, 20};
    const int dirs[] = {1, -1, 1, -1, 1};
    for (unsigned i = 0; i < 5; ++i) {
      burst_t *b = &bursts[fixture_bursts + i];
      assert(b->complete && b->count == counts[i] && b->emitted == counts[i] &&
             b->dir == dirs[i]);
    }
    assert(game.state == APP_GAME_PLAYING && arm.rotation->position_valid &&
           arm.rotation->position_steps == 25);
    assert(rotation_steps == 25 && rotation_edges == 30 && rotation_checks &&
           led_frames && oled_rows);
    assert(sensor_raw[0] == 64 && sensor_raw[1] == 96 && position_writes[0] &&
           position_writes[1]);
    assert(magnet_height[1] == 40 && magnet_value[1] &&
           magnet_height[2] == 30 && !magnet_value[2]);
    if (!strcmp(argv[1], "retry")) {
      unsigned starts = pwm_starts, magnets = magnet_writes;
      hp_reply_t retry = send_request(&pick);
      assert(retry.phase == HP_COMPLETE && retry.result == MOTION_OK);
      steps(30);
      assert(starts == pwm_starts && magnets == magnet_writes &&
             host.duplicate_count == 2);
      hp_command_t collision = pick;
      collision.value[2] = 39;
      retry = send_request(&collision);
      assert(retry.phase == HP_REJECTED && retry.result == MOTION_INVALID &&
             retry.detail == HP_DETAIL_ID_COLLISION);
      assert(starts == pwm_starts && magnets == magnet_writes);
    }
  } else if (!strcmp(argv[1], "pause-identity")) {
    repeated_pause_identity();
  } else if (!strcmp(argv[1], "paused-driver-fault")) {
    assert(argc >= 3);
    unsigned injection = (unsigned)atoi(argv[2]);
    paused_driver_fault(injection % 2, injection / 2);
  } else if (!strcmp(argv[1], "ui-during-stop") ||
             !strcmp(argv[1], "ui-stop-timeout") ||
             !strcmp(argv[1], "host-after-ui-stop")) {
    assert(argc >= 3);
    stop_with_ui((hp_opcode_t)atoi(argv[2]),
                 !strcmp(argv[1], "ui-stop-timeout"),
                 !strcmp(argv[1], "host-after-ui-stop"));
  } else if (!strcmp(argv[1], "lease") || !strcmp(argv[1], "stale")) {
    reach_stage(SEQ_PICK_DWELL);
    if (!strcmp(argv[1], "lease"))
      check_ok(simple(HP_ARM, 25));
    else
      drop_motor_feedback = true;
    for (unsigned n = 0; n < 150 && armed; ++n)
      step();
    assert(!armed && game.state == APP_GAME_FAULT);
    assert(arm.fault ==
           (!strcmp(argv[1], "lease") ? MOTION_TIMEOUT : MOTION_STALE));
    hp_reply_t r = wait_complete(pick.id, 10);
    assert(r.result == arm.fault);
    quiet_after_fault(pwm_starts, magnet_writes);
  } else if (!strcmp(argv[1], "pause") || !strcmp(argv[1], "button-pause") ||
             !strcmp(argv[1], "pause-recovery")) {
    reach_stage(SEQ_PICK_DWELL);
    unsigned magnets = magnet_writes;
    if (strcmp(argv[1], "button-pause")) {
      hp_command_t pause = command(HP_GAME_CONTROL, HP_GAME_PAUSE);
      check_ok(send_request(&pause));
      check_ok(wait_complete(pause.id, 2100));
    } else {
      GPIOB->idr &= ~BUTTON1_Pin;
      steps(UI_INPUTS_DEBOUNCE_MS + 3);
      for (unsigned n = 0; n < 2100 && local_stop_wait; ++n)
        step();
      assert(!local_stop_wait);
      steps(50); /* Held button cannot resume. */
    }
    assert(game.state == APP_GAME_PAUSED && !armed && arm.ef->magnet_on);
    hp_reply_t r = wait_complete(pick.id, 10);
    assert(r.result == MOTION_CANCELLED);
    if (strcmp(argv[1], "pause-recovery")) {
      r = simple(HP_GAME_CONTROL, HP_GAME_RESUME);
      assert(r.result != MOTION_OK);
      assert(game.state ==
             APP_GAME_PAUSED); /* Rejected resume is not a device fault. */
    }
    quiet_after_fault(pwm_starts, magnets);
    controller_mode[0] = controller_mode[1] = MOTEUS_MODE_STOPPED;
    steps(20);
    check_ok(simple(HP_RECOVER, 0));
    assert(game.state == APP_GAME_PAUSED && !arm.rotation->position_valid &&
           !arm.ef->position_valid);
    check_ok(simple(HP_REFERENCE, 0));
    check_ok(simple(HP_REFERENCE, 1));
    check_ok(simple(HP_ARM, 10000));
    ledger_homed = false;
    rotation_homed = false;
    hp_command_t home = command(HP_HOME_Z, 0);
    check_ok(send_request(&home));
    check_ok(wait_complete(home.id, 200));
    hp_command_t lift = command(HP_MOVE_Z, 0);
    lift.value[0] = 50;
    check_ok(send_request(&lift));
    check_ok(wait_complete(lift.id, 100));
    home = command(HP_HOME_ROTATION, 0);
    check_ok(send_request(&home));
    check_ok(wait_complete(home.id, 150));
    assert(arm.ef->position_valid && arm.rotation->position_valid &&
           magnet_writes == magnets);
    check_ok(simple(HP_GAME_CONTROL, HP_GAME_RESUME));
    assert(game.state == APP_GAME_PLAYING);
    unsigned starts = pwm_starts, edges = rotation_edges;
    r = send_request(&pick);
    assert(r.result == MOTION_CANCELLED || r.detail == HP_DETAIL_OLD_ID);
    steps(30);
    assert(pwm_starts == starts && rotation_edges == edges &&
           magnet_writes == magnets);
    hp_command_t end = command(HP_GAME_CONTROL, HP_GAME_END);
    check_ok(send_request(&end));
    check_ok(wait_complete(end.id, 2100));
    assert(game.state == APP_GAME_GAME_OVER && !armed);
    check_ok(simple(HP_GAME_CONTROL, HP_GAME_RESET));
    assert(game.state == APP_GAME_SETUP && !armed);
  } else if (!strcmp(argv[1], "stop") || !strcmp(argv[1], "disarm")) {
    assert(argc >= 3);
    unsigned stage_target = (unsigned)atoi(argv[2]);
    reach_stage(stage_target);
    /* Let even the first XY POSITION reply arrive before requesting HOLD. */
    if (stage_target == SEQ_APPROACH || stage_target == SEQ_TRANSPORT)
      step();
    bool magnet = arm.ef->magnet_on, enabled = arm.ef->enabled;
    unsigned magnets = magnet_writes;
    hp_command_t stop =
        command(!strcmp(argv[1], "stop") ? HP_STOP : HP_DISARM, 0);
    hp_reply_t r = send_request(&stop);
    check_ok(r);
    unsigned starts = pwm_starts;
    assert(!armed && arm.ef->magnet_on == magnet &&
           arm.ef->enabled == enabled && magnet_writes == magnets);
    r = wait_complete(stop.id, 2100);
    check_ok(r);
    quiet_after_fault(starts, magnets);
    hp_reply_t retry = send_request(&stop);
    assert(retry.phase == HP_COMPLETE && retry.result == MOTION_OK);
    retry = send_request(&pick);
    assert(retry.phase == HP_COMPLETE && retry.result == MOTION_DEVICE_FAULT);
    assert(starts == pwm_starts && magnets == magnet_writes);
  } else if (!strcmp(argv[1], "spi")) {
    assert(argc >= 3);
    reach_stage(SEQ_PICK_DWELL);
    fail_spi_job = (unsigned)atoi(argv[2]);
    assert(fail_spi_job < 4);
    unsigned magnets = magnet_writes;
    for (unsigned n = 0; n < 80 && armed; ++n)
      step();
    assert(!armed && arm.fault != MOTION_OK &&
           arm.sequence.stage == SEQ_FAULT && arm.ef->magnet_on);
    unsigned starts = pwm_starts;
    quiet_after_fault(starts, magnets);
    hp_reply_t retry = send_request(&pick);
    assert(retry.phase == HP_COMPLETE && retry.result == arm.fault);
  } else if (!strcmp(argv[1], "partial") || !strcmp(argv[1], "midstop")) {
    while (arm.ef->phase != EF_MOVING)
      step();
    steps(7);
    assert(bursts[burst_count - 1].emitted == 7);
    assert(arm.ef->position_steps == 0 && plant_steps == 7);
    unsigned magnets = magnet_writes, starts = pwm_starts;
    if (!strcmp(argv[1], "partial")) {
      /* A deliberately premature stopped counter without UIF is observable
       * through the actual driver's existing completion predicate. */
      bursts[burst_count - 1].stopped = true;
      fake_tim.CR1 &= ~TIM_CR1_CEN;
      fake_tim.SR &= ~TIM_FLAG_UPDATE;
      step();
      assert(arm.fault == MOTION_DEVICE_FAULT);
    } else
      check_ok(simple(HP_STOP, 0));
    quiet_after_fault(starts, magnets);
    assert(plant_steps == (!strcmp(argv[1], "partial") ? 7 : 8));
    assert(arm.ef->position_steps == 0 && !arm.ef->position_valid);
  } else if (!strcmp(argv[1], "recovery")) {
    reach_stage(SEQ_PICK_DWELL);
    check_ok(simple(HP_STOP, 0));
    while (host.active_id)
      step();
    assert(arm.ef->magnet_on && !arm.ef->position_valid);
    /* External supported-load service explicitly reports stopped controllers.
     * This is not a model response to failed CAN or an automatic release. */
    controller_mode[0] = controller_mode[1] = MOTEUS_MODE_STOPPED;
    steps(20);
    unsigned starts = pwm_starts, magnets = magnet_writes;
    check_ok(simple(HP_RECOVER, 0));
    assert(!arm.ef->position_valid && arm.ef->magnet_on && !armed &&
           pwm_starts == starts && magnet_writes == magnets);
    assert(!arm.joint[0]->calibrated && !arm.joint[1]->calibrated);
    check_ok(simple(HP_REFERENCE, 0));
    check_ok(simple(HP_REFERENCE, 1));
    check_ok(simple(HP_ARM, 10000));
    ledger_homed = false;
    hp_command_t home = command(HP_HOME_Z, 0);
    check_ok(send_request(&home));
    check_ok(wait_complete(home.id, 200));
    assert(plant_steps == 0 && arm.ef->position_valid && arm.ef->magnet_on);
    assert(magnet_writes == magnets);
  } else
    assert(!"unknown scenario");
  report();
  return 0;
}
