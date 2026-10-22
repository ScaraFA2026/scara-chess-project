#ifndef Z_SENSOR_HAL_STUB
#define Z_SENSOR_HAL_STUB
#include <stdint.h>
#include <stddef.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT} HAL_StatusTypeDef;
typedef enum {GPIO_PIN_RESET,GPIO_PIN_SET} GPIO_PinState;
typedef struct {uint32_t odr,idr;} GPIO_TypeDef;
typedef struct {uint32_t Pin,Mode,Pull,Speed;} GPIO_InitTypeDef;
typedef struct {uint32_t DataSize,CLKPolarity,CLKPhase,FirstBit;} SPI_InitTypeDef;
typedef struct {void *Instance; SPI_InitTypeDef Init;} SPI_HandleTypeDef;
typedef struct {uint32_t CR1,BDTR,CCMR1,CCER,ARR,CCR1,RCR,CNT,SR;} TIM_TypeDef;
typedef struct {uint32_t Prescaler,Period,RepetitionCounter;} TIM_InitTypeDef;
typedef struct {TIM_TypeDef *Instance; TIM_InitTypeDef Init;} TIM_HandleTypeDef;
typedef struct {uint32_t CFGR;} RCC_TypeDef;
extern TIM_TypeDef test_tim1;
extern RCC_TypeDef test_rcc;
#define TIM1 (&test_tim1)
#define RCC (&test_rcc)
#define RCC_CFGR_PPRE2 0x3800
#define TIM_CHANNEL_1 0
#define TIM_CR1_CEN 1
#define TIM_CR1_OPM 8
#define TIM_CR1_DIR 16
#define TIM_CR1_CMS 96
#define TIM_BDTR_MOE 32768
#define TIM_CCMR1_OC1M 0x10070
#define TIM_CCMR1_CC1S 3
#define TIM_OCMODE_PWM2 0x70
#define TIM_CCER_CC1P 2
#define TIM_EVENTSOURCE_UPDATE 1
#define TIM_FLAG_UPDATE 1
#define SPI_DATASIZE_8BIT 8
#define SPI_DATASIZE_16BIT 16
#define SPI_POLARITY_LOW 0
#define SPI_POLARITY_HIGH 1
#define SPI_PHASE_2EDGE 1
#define SPI_FIRSTBIT_MSB 0
#define HAL_SPI_STATE_READY 0
#define GPIO_MODE_OUTPUT_PP 1
#define GPIO_NOPULL 0
#define GPIO_SPEED_FREQ_LOW 0
#define __NOP() ((void)0)
#define __HAL_TIM_SET_COUNTER(t,x) ((t)->Instance->CNT=(x))
#define __HAL_TIM_CLEAR_FLAG(t,f) ((t)->Instance->SR &= ~(f))
uint32_t HAL_RCC_GetPCLK2Freq(void);
uint32_t HAL_GetTick(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *,uint16_t,GPIO_PinState);
void HAL_GPIO_Init(GPIO_TypeDef *,GPIO_InitTypeDef *);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *,uint16_t);
int HAL_SPI_GetState(SPI_HandleTypeDef *);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *,uint8_t *,uint8_t *,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *,uint32_t);
#endif
