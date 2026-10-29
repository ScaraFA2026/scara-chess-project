#include "led_strip.h"
#include "main.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

TIM_TypeDef led_test_tim2;
RCC_TypeDef led_test_rcc;
GPIO_TypeDef led_test_gpio;
uint32_t led_test_primask;
TIM_HandleTypeDef htim2;
static DMA_HandleTypeDef dma;
static uint32_t now, pclk, starts;
static HAL_StatusTypeDef start_result;
static const uint16_t *active_frame;
static uint16_t frame_length;
static bool dma_active;

uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return pclk; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState level) {
    assert(pin == LED_DATA_TIMER_Pin); p->level = (uint32_t)level;
}
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *config) {
    assert(config->Pin == LED_DATA_TIMER_Pin); p->mode = config->Mode;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *t, uint32_t channel,
                                      const uint32_t *data, uint16_t length) {
    assert(t == &htim2 && channel == TIM_CHANNEL_2 && !dma_active);
    assert(t->Instance->PSC == 0 && t->Instance->ARR == 212 && t->Instance->CCR2 == 0);
    assert(led_test_gpio.mode == GPIO_MODE_AF_PP);
    assert(led_test_primask == 1);
    ++starts;
    active_frame = (const uint16_t *)data;
    frame_length = length;
    dma_active = start_result == HAL_OK;
    return start_result;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop_DMA(TIM_HandleTypeDef *t, uint32_t channel) {
    assert(t == &htim2 && channel == TIM_CHANNEL_2);
    dma_active = false;
    return HAL_OK;
}
static void setup(void) {
    memset(&led_test_tim2, 0, sizeof(led_test_tim2));
    memset(&led_test_rcc, 0, sizeof(led_test_rcc));
    memset(&htim2, 0, sizeof(htim2));
    dma.Init = (DMA_InitTypeDef){.Request = DMA_REQUEST_TIM2_CH2, .Mode = DMA_NORMAL,
        .Direction = DMA_MEMORY_TO_PERIPH, .PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD,
        .MemDataAlignment = DMA_MDATAALIGN_HALFWORD, .MemInc = DMA_MINC_ENABLE,
        .PeriphInc = DMA_PINC_DISABLE};
    htim2.Instance = TIM2; htim2.hdma[TIM_DMA_ID_CC2] = &dma;
    starts = now = led_test_primask = 0;
    pclk = LED_STRIP_TIMER_HZ; start_result = HAL_OK; dma_active = false;
    led_strip_init();
    assert(led_strip_healthy() && !dma_active && led_test_primask == 0);
    assert(led_test_gpio.mode == GPIO_MODE_OUTPUT_PP && led_test_gpio.level == 0);
}
static void tick(uint32_t time) { now = time; led_strip_tick(now); }
static void complete(void) {
    /* Model a normal finite DMA draining the entire immutable frame. */
    assert(dma_active && frame_length == LED_STRIP_FRAME_SLOTS);
    assert(active_frame[frame_length - 1] == 0);
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_2;
    HAL_TIM_PWM_PulseFinishedCallback(&htim2);
    htim2.Channel = 0;
    assert(!dma_active && led_strip_healthy());
    assert(led_test_gpio.mode == GPIO_MODE_OUTPUT_PP && led_test_gpio.level == 0);
}
static uint8_t decode(unsigned pixel, unsigned grb) {
    uint8_t value = 0;
    for (unsigned i = 0; i < 8; ++i) {
        uint16_t high = active_frame[2 + pixel * 24 + grb * 8 + i];
        assert(high == LED_STRIP_ONE_HIGH_TICKS || high == LED_STRIP_ZERO_HIGH_TICKS);
        value = (uint8_t)((value << 1) | (high == LED_STRIP_ONE_HIGH_TICKS));
    }
    return value;
}
static void test_encoding_and_queue(void) {
    setup();
    tick(0); assert(starts == 0);
    tick(1); assert(starts == 0); /* Next tick edge alone is insufficient. */
    tick(2); assert(starts == 1 && dma_active);
    for (unsigned p = 0; p < LED_STRIP_PIXELS; ++p)
        for (unsigned c = 0; c < 3; ++c) assert(decode(p, c) == 0);
    assert(active_frame[0] == 0 && active_frame[1] == 0);
    for (unsigned i = 2 + LED_STRIP_PIXELS * 24; i < frame_length; ++i)
        assert(active_frame[i] == 0);
    assert((uint64_t)(LED_STRIP_RESET_SLOTS - 2) * 213 * 1000000 >
           (uint64_t)170000000 * 300);
    assert((uint64_t)(LED_STRIP_PERIOD_TICKS - LED_STRIP_ONE_HIGH_TICKS) * 1000000000 >=
           (uint64_t)LED_STRIP_TIMER_HZ * 580U);
    uint16_t original[LED_STRIP_FRAME_SLOTS]; memcpy(original, active_frame, sizeof(original));
    assert(led_strip_set_status(255, 18, 1));
    tick(3); assert(starts == 1 && !memcmp(original, active_frame, sizeof(original)));
    now = 4; complete();
    led_strip_tick(3); assert(starts == 1); /* Stale foreground timestamp. */
    tick(4); assert(starts == 1);
    tick(5); assert(starts == 1);
    tick(6); assert(starts == 2);
    for (unsigned p = 0; p < LED_STRIP_PIXELS; ++p) {
        assert(decode(p, 0) == 18 && decode(p, 1) == LED_STRIP_STATUS_MAX && decode(p, 2) == 1);
    }
    now = 8; complete();
    assert(led_strip_set_status(255, 18, 1));
    tick(100); assert(starts == 2); /* Identical requests do not retransmit. */
}
static void test_callbacks_and_timeout(void) {
    setup(); tick(2);
    TIM_HandleTypeDef other = htim2; other.Channel = HAL_TIM_ACTIVE_CHANNEL_2;
    HAL_TIM_ErrorCallback(&other); HAL_TIM_PWM_PulseFinishedCallback(&other);
    assert(dma_active);
    htim2.Channel = 1; HAL_TIM_ErrorCallback(&htim2); HAL_TIM_PWM_PulseFinishedCallback(&htim2);
    assert(dma_active);
    tick(21); assert(dma_active);
    tick(22); assert(!dma_active && !led_strip_healthy());
    assert(led_strip_last_result() == MOTION_TIMEOUT && led_test_gpio.level == 0);
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_2; HAL_TIM_PWM_PulseFinishedCallback(&htim2);
    assert(led_strip_last_result() == MOTION_TIMEOUT); /* Late completion cannot heal fault. */
    assert(!led_strip_set_status(1, 2, 3));
    led_strip_stop(); tick(30); assert(starts == 1 && !led_strip_healthy());
    setup(); tick(2); htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_2;
    HAL_TIM_ErrorCallback(&htim2);
    assert(!dma_active && led_strip_last_result() == MOTION_DEVICE_FAULT);
    setup(); start_result = HAL_ERROR; tick(2);
    assert(!dma_active && !led_strip_healthy() && led_test_gpio.mode == GPIO_MODE_OUTPUT_PP);
}
static void test_stop_and_wrap(void) {
    setup(); assert(led_strip_set_status(1, 2, 3)); tick(2);
    /* Startup must send black even if a status request arrives first. */
    assert(decode(0, 0) == 0 && decode(0, 1) == 0 && decode(0, 2) == 0);
    now=5;complete();tick(7);assert(starts==2&&dma_active);
    assert(decode(0,0)==2&&decode(0,1)==1&&decode(0,2)==3);
    /* Abort a NONBLACK frame at physical 7.999 ms (HAL tick 7). The next
     * edge at 8.000 ms is only 1 us later and must not restart DMA. */
    now=7;led_strip_stop();assert(!dma_active);
    led_strip_tick(6);assert(starts==2); /* Stale foreground timestamp. */
    tick(7);assert(starts==2);
    tick(8);assert(starts==2&&!dma_active);
    tick(9);assert(starts==3&&dma_active);
    for (unsigned p=0;p<LED_STRIP_PIXELS;++p)
        for(unsigned c=0;c<3;++c)assert(decode(p,c)==0);
    now=12;complete();tick(14);assert(starts==3);
    now=UINT32_MAX-2;led_strip_init();tick(UINT32_MAX-1);assert(!dma_active);
    tick(UINT32_MAX);assert(dma_active);tick(18);assert(dma_active);tick(19);
    assert(led_strip_last_result()==MOTION_TIMEOUT&&!dma_active);
    setup();pclk=160000000;led_strip_init();
    assert(!led_strip_healthy()&&led_strip_last_result()==MOTION_NOT_CONFIGURED);
    setup();dma.Init.Mode=1;led_strip_init();assert(!led_strip_healthy());
}

int main(void) {
    test_encoding_and_queue(); test_callbacks_and_timeout(); test_stop_and_wrap();
    puts("led strip DMA model tests passed");
    return 0;
}
