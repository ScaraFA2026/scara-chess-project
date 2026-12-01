#include "board.h"
#include "protocol.h"
#include "main.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>
extern SPI_HandleTypeDef hspi3;
extern FDCAN_HandleTypeDef hfdcan1;
static OledBank screens;
static volatile bool ready;
static unsigned previous_ab;
static int partial;
static volatile int detents;
static bool btn_sample, btn_stable;
static uint32_t changed;

static unsigned read_ab(void)
{
    return (HAL_GPIO_ReadPin(ROT_A_GPIO_GPIO_Port, ROT_A_GPIO_Pin) ? 2U : 0U) |
            (HAL_GPIO_ReadPin(ROT_B_GPIO_GPIO_Port, ROT_B_GPIO_Pin) ? 1U : 0U);
}
void board_init(void)
{
    OledConfig config = {.spi=&hspi3,
        .cs={{CS_SCREEN1_GPIO_Port,CS_SCREEN1_Pin}, {CS_SCREEN2_GPIO_Port,CS_SCREEN2_Pin},
             {CS_SCREEN3_GPIO_Port,CS_SCREEN3_Pin}},
        .dc={OLED_DC_GPIO_Port,OLED_DC_Pin}, .reset={OLED_RST_GPIO_Port,OLED_RST_Pin},
        .timeout_ms=50};
    (void)oled_init(&screens, &config);
    GPIO_InitTypeDef gpio = {.Pin=ROT_A_GPIO_Pin|ROT_B_GPIO_Pin,.Mode=GPIO_MODE_INPUT,.Pull=GPIO_PULLUP};
    HAL_GPIO_Init(GPIOB, &gpio);
    previous_ab = read_ab();
    btn_sample = btn_stable = HAL_GPIO_ReadPin(BUTTON1_GPIO_Port, BUTTON1_Pin) == GPIO_PIN_RESET;
    ready = true;
}
void board_tick(void)
{
    if (!ready) return;
    static const int8_t delta[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
    unsigned ab = read_ab();
    if ((ab ^ previous_ab) == 3) partial = 0;
    else partial += delta[(previous_ab << 2) | ab];
    if (ab == 3) {
        if (partial == 4 && detents < 30) ++detents;
        if (partial == -4 && detents > -30) --detents;
        partial = 0;
    }
    previous_ab = ab;
}
int board_detents(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    int change = detents;
    detents = 0;
    __set_PRIMASK(mask);
    return change;
}
bool board_pressed(void)
{
    bool pressed = HAL_GPIO_ReadPin(BUTTON1_GPIO_Port, BUTTON1_Pin) == GPIO_PIN_RESET;
    uint32_t now = HAL_GetTick();
    if (pressed != btn_sample) { btn_sample = pressed; changed = now; }
    if (pressed == btn_stable || now-changed < 20) return false;
    btn_stable = pressed;
    return pressed;
}
bool board_receive(unsigned *id, uint8_t *data, unsigned *length)
{
    static const uint8_t lengths[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
    FDCAN_RxHeaderTypeDef rx;
    if (!HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO1) ||
        HAL_FDCAN_GetRxMessage(&hfdcan1,FDCAN_RX_FIFO1,&rx,data) != HAL_OK) return false;
    *id = rx.Identifier;
    *length = (rx.IdType==FDCAN_STANDARD_ID && rx.RxFrameType==FDCAN_DATA_FRAME &&
               rx.FDFormat==FDCAN_FD_CAN && rx.BitRateSwitch==FDCAN_BRS_ON &&
               rx.DataLength < sizeof lengths) ? lengths[rx.DataLength] : 0;
    return true;
}
bool board_send(unsigned id, const uint8_t *data, unsigned length)
{
    if (length > 8) return false;
    FDCAN_TxHeaderTypeDef tx = {.Identifier=id, .IdType=FDCAN_STANDARD_ID,
        .TxFrameType=FDCAN_DATA_FRAME, .DataLength=length, .ErrorStateIndicator=FDCAN_ESI_ACTIVE,
        .BitRateSwitch=FDCAN_BRS_ON, .FDFormat=FDCAN_FD_CAN, .TxEventFifoControl=FDCAN_NO_TX_EVENTS};
    uint8_t payload[8] = {0};
    memcpy(payload,data,length);
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&tx,payload) == HAL_OK;
}
uint32_t board_now(void) { return HAL_GetTick(); }
void board_display(const char *info, const char *state, unsigned elo,
                   const uint8_t taken[10], uint16_t move, bool ack_late,
                   const char *queen_pawn_squares)
{
    static const unsigned points[] = {1,3,3,5,9};
    int material = 0;
    char line[44];
    oled_clear(&screens,OLED_1);
    oled_text(&screens,OLED_1,0,0,"Chess robot");
    oled_text(&screens,OLED_1,0,18,info);
    if (ack_late) oled_text(&screens,OLED_1,0,36,"Jetson no event ACK (2 seconds)");
    if (queen_pawn_squares[0]) {
        snprintf(line,sizeof line,"Pawn plays queen%s",queen_pawn_squares);
        oled_text(&screens,OLED_1,0,51,line);
    }
    oled_refresh(&screens,OLED_1);
    oled_clear(&screens,OLED_2);
    oled_text(&screens,OLED_2,0,0,state);
    for (unsigned i=0; i<5; ++i) material += ((int)taken[i+5]-taken[i])*(int)points[i];
    snprintf(line,sizeof line,"Elo %u Move %u White capture score %+d",elo,move,material);
    oled_text(&screens,OLED_2,0,15,line);
    for (unsigned side=0; side<2; ++side) {
        const uint8_t *p = taken + side*5;
        snprintf(line,sizeof line,"%s took P%u N%u B%u R%u Q%u",side?"White":"Black",
                 p[0],p[1],p[2],p[3],p[4]);
        oled_text(&screens,OLED_2,0,31+15*side,line);
    }
    oled_refresh(&screens,OLED_2);
}
