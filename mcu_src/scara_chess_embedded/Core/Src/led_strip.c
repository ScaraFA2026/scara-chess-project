#include "led_strip.h"
#include "main.h"
#include <string.h>

extern TIM_HandleTypeDef htim2;
static uint16_t frame[LED_STRIP_FRAME_SLOTS] __attribute__((aligned(4)));
static uint8_t requested[3];
static bool initialized, pending, black_required;
static volatile bool busy;
static volatile motion_result_t result = MOTION_NOT_CONFIGURED;
static uint32_t started_ms;
static volatile uint32_t low_since_ms;

_Static_assert(LED_STRIP_FRAME_SLOTS <= UINT16_MAX, "HAL DMA count must fit");
_Static_assert((uint64_t)(LED_STRIP_RESET_SLOTS - 2U) * LED_STRIP_PERIOD_TICKS * 1000000U >=
               (uint64_t)LED_STRIP_TIMER_HZ * 300U, "reset low must exceed 300 us");

static uint32_t lock_irq(void) { uint32_t p = __get_PRIMASK(); __disable_irq(); return p; }
static void unlock_irq(uint32_t p) { __set_PRIMASK(p); }
static bool elapsed(uint32_t now, uint32_t since, uint32_t delay) {
    uint32_t interval = now - since;
    /* A caller's foreground timestamp may predate the completion IRQ. */
    return interval <= INT32_MAX && interval >= delay;
}
static void data_pin(uint32_t mode) {
    GPIO_InitTypeDef pin = {0};
    HAL_GPIO_WritePin(LED_DATA_TIMER_GPIO_Port, LED_DATA_TIMER_Pin, GPIO_PIN_RESET);
    pin.Pin = LED_DATA_TIMER_Pin;
    pin.Mode = mode;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    pin.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(LED_DATA_TIMER_GPIO_Port, &pin);
}
static void hold_low(void) {
    /* Disable request/counter first even if a HAL error left partial state.
     * A GPIO low also defines the line while CC2 is disabled. */
    htim2.Instance->DIER &= ~TIM_DIER_CC2DE;
    htim2.Instance->CR1 &= ~TIM_CR1_CEN;
    (void)HAL_TIM_PWM_Stop_DMA(&htim2, TIM_CHANNEL_2);
    htim2.Instance->CCR2 = 0;
    data_pin(GPIO_MODE_OUTPUT_PP);
    busy = false;
    low_since_ms = HAL_GetTick(); /* Capture after the actual GPIO-low handoff. */
}
static void fail(motion_result_t fault) {
    hold_low();
    pending = false;
    result = fault;
}
static bool configured(void) {
    DMA_HandleTypeDef *dma = htim2.hdma[TIM_DMA_ID_CC2];
    uint32_t apb = HAL_RCC_GetPCLK1Freq();
    uint32_t clock = (RCC->CFGR & RCC_CFGR_PPRE1) ? apb * 2U : apb;
    return htim2.Instance == TIM2 && clock == LED_STRIP_TIMER_HZ && dma &&
           dma->Init.Request == DMA_REQUEST_TIM2_CH2 && dma->Init.Mode == DMA_NORMAL &&
           dma->Init.Direction == DMA_MEMORY_TO_PERIPH &&
           dma->Init.PeriphDataAlignment == DMA_PDATAALIGN_HALFWORD &&
           dma->Init.MemDataAlignment == DMA_MDATAALIGN_HALFWORD &&
           dma->Init.MemInc == DMA_MINC_ENABLE && dma->Init.PeriphInc == DMA_PINC_DISABLE;
}
void led_strip_init(void) {
    uint32_t p = lock_irq();
    initialized = false;
    busy = pending = false;
    result = MOTION_NOT_CONFIGURED;
    if (!configured()) {
        /* MX_GPIO_Init already leaves the pin available; avoid dereferencing
         * an absent timer/DMA handle if called before peripheral setup. */
        data_pin(GPIO_MODE_OUTPUT_PP);
        unlock_irq(p);
        return;
    }
    initialized = true;
    hold_low();
    memset(requested, 0, sizeof(requested));
    pending = true;
    black_required = true;
    result = MOTION_OK;
    unlock_irq(p);
}
bool led_strip_healthy(void) {
    return initialized && (result == MOTION_OK || result == MOTION_BUSY);
}
motion_result_t led_strip_last_result(void) { return result; }
bool led_strip_set_status(uint8_t red, uint8_t green, uint8_t blue) {
    if (!led_strip_healthy()) return false;
    uint8_t rgb[3] = {red, green, blue};
    for (unsigned i = 0; i < 3; ++i)
        if (rgb[i] > LED_STRIP_STATUS_MAX) rgb[i] = LED_STRIP_STATUS_MAX;
    if (memcmp(rgb, requested, sizeof(rgb)) != 0) {
        memcpy(requested, rgb, sizeof(rgb));
        pending = true;
    }
    return true;
}
static void encode_frame(bool black) {
    memset(frame, 0, sizeof(frame));
    unsigned out = 2U; /* Start with inactive PWM while the preload settles. */
    const uint8_t grb[] = {black ? 0 : requested[1], black ? 0 : requested[0], black ? 0 : requested[2]};
    for (unsigned pixel = 0; pixel < LED_STRIP_PIXELS; ++pixel)
        for (unsigned color = 0; color < 3; ++color)
            for (unsigned bit = 0; bit < 8; ++bit)
                frame[out++] = (grb[color] & (0x80U >> bit)) ?
                    LED_STRIP_ONE_HIGH_TICKS : LED_STRIP_ZERO_HIGH_TICKS;
    /* 256 zero slots yield >318 us even excluding two preload/end slots.
     * DMA_NORMAL ends with CCR2=0, so a delayed completion IRQ remains low. */
}
void led_strip_tick(uint32_t now) {
    uint32_t p = lock_irq();
    if (!led_strip_healthy()) { unlock_irq(p); return; }
    if (busy) {
        if (elapsed(now, started_ms, LED_STRIP_TIMEOUT_MS))
            fail(MOTION_TIMEOUT);
        unlock_irq(p);
        return;
    }
    /* One millisecond tick crossing can represent only a few microseconds.
     * Require two transitions so an aborted frame receives >300 us reset. */
    bool ready = pending && elapsed(now, low_since_ms, LED_STRIP_MIN_RESET_MS);
    unlock_irq(p);
    if (!ready) return;
    /* No DMA owns frame here. Foreground-only API keeps requested stable. */
    encode_frame(black_required);
    p = lock_irq();
    pending = false;
    if (black_required) {
        /* A status request arriving immediately after init/stop cannot skip
         * the black frame. Send that request after the clear completes. */
        black_required = false;
        pending = requested[0] || requested[1] || requested[2];
    }
    htim2.Instance->CR1 &= ~(TIM_CR1_CEN | TIM_CR1_OPM);
    htim2.Instance->PSC = 0;
    htim2.Instance->ARR = LED_STRIP_PERIOD_TICKS - 1U;
    htim2.Instance->CCR2 = 0;
    htim2.Instance->CNT = 0;
    htim2.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC2);
    data_pin(GPIO_MODE_AF_PP);
    busy = true;
    started_ms = now;
    result = MOTION_BUSY;
    /* HAL takes a word pointer; DMA alignment is explicitly HALFWORD. */
    if (HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_2, (const uint32_t *)frame,
                              (uint16_t)LED_STRIP_FRAME_SLOTS) != HAL_OK)
        fail(MOTION_DEVICE_FAULT);
    unlock_irq(p);
}
void led_strip_stop(void) {
    uint32_t p = lock_irq();
    if (initialized) {
        bool healthy = led_strip_healthy();
        hold_low();
        memset(requested, 0, sizeof(requested));
        pending = healthy;
        black_required = healthy;
        if (healthy) result = MOTION_OK;
    }
    unlock_irq(p);
}
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *timer) {
    if (timer != &htim2 || timer->Instance != TIM2 ||
        timer->Channel != HAL_TIM_ACTIVE_CHANNEL_2 || !initialized || !busy) return;
    hold_low();
    result = MOTION_OK;
}
void HAL_TIM_ErrorCallback(TIM_HandleTypeDef *timer) {
    if (timer != &htim2 || timer->Instance != TIM2 ||
        timer->Channel != HAL_TIM_ACTIVE_CHANNEL_2 || !initialized || !busy) return;
    fail(MOTION_DEVICE_FAULT);
}
