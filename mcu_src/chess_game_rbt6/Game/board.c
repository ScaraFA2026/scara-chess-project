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
static bool turn_sample, turn_down, turn_armed;
static uint32_t turn_changed;
static bool knob_sample, knob_down, knob_active;
static Screen knob_screen;
static uint32_t knob_changed, knob_started;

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
        .rotate_180=true, .active_mask=1U << OLED_3, .timeout_ms=50};
    (void)oled_init(&screens, &config);
    GPIO_InitTypeDef gpio = {.Pin=ROT_A_GPIO_Pin|ROT_B_GPIO_Pin,.Mode=GPIO_MODE_INPUT,.Pull=GPIO_PULLUP};
    HAL_GPIO_Init(GPIOB, &gpio);
    previous_ab = read_ab();
    turn_sample = turn_down = HAL_GPIO_ReadPin(BUTTON1_GPIO_Port, BUTTON1_Pin) == GPIO_PIN_RESET;
    knob_sample = knob_down = HAL_GPIO_ReadPin(ROT_BTN_GPIO_Port, ROT_BTN_Pin) == GPIO_PIN_RESET;
    ready = true;
}
void board_tick(void)
{
    if (!ready) return;
    /* From idle (AB=11), A leading B counts one clockwise detent. */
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
bool board_turn_pressed(bool enabled)
{
    bool down = HAL_GPIO_ReadPin(BUTTON1_GPIO_Port, BUTTON1_Pin) == GPIO_PIN_RESET;
    uint32_t now = HAL_GetTick();
    if (down != turn_sample) {
        turn_sample = down;
        turn_changed = now;
        turn_armed = down && enabled;
    }
    if (!enabled) turn_armed = false;
    if (down == turn_down || now - turn_changed < 20U) return false;
    turn_down = down;
    return down && turn_armed;
}
KnobGesture board_knob_gesture(Screen screen, bool enabled)
{
    bool down = HAL_GPIO_ReadPin(ROT_BTN_GPIO_Port, ROT_BTN_Pin) == GPIO_PIN_RESET;
    uint32_t now = HAL_GetTick();
    if (down != knob_sample) {
        knob_sample = down;
        knob_changed = now;
        if (down && !knob_down) {
            knob_screen = screen;
            knob_active = enabled;
            knob_started = now;
        }
    }
    if (!enabled || screen != knob_screen) knob_active = false;
    if (knob_sample != knob_down && now - knob_changed >= 20U) {
        knob_down = knob_sample;
        if (!knob_down && knob_active) {
            knob_active = false;
            return knob_changed - knob_started >= 1200U ? KNOB_HOLD : KNOB_CLICK;
        }
    }
    if (knob_down && knob_sample && knob_active && now - knob_started >= 1200U) {
        knob_active = false;
        return KNOB_HOLD;
    }
    return KNOB_NONE;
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
void board_display(Screen screen, const char *info, const char *state, unsigned elo,
                   const uint8_t taken[10], uint16_t move, bool ack_late,
                   const char *queen_pawn_squares)
{
    char line[48];
    const char *warning = "NONE";
    const char *message = info;
    if (screen == POSITION_MISMATCH) warning = state;
    if (screen == FAILED || screen == OFFLINE) {
        warning = info;
        message = screen == FAILED ? "Game stopped. Check hardware or Jetson." : "Waiting for Jetson connection.";
    }
    if (ack_late && screen != FAILED) warning = "Jetson event ACK late";

    switch (screen) {
    case WHITE: case CHECK_WHITE: snprintf(line,sizeof line,"TURN: WHITE"); break;
    case ROBOT: case POSITION_MISMATCH: case RECHECK_POSITION:
        snprintf(line,sizeof line,"TURN: BLACK"); break;
    case SETUP: case SETUP_RETRY: snprintf(line,sizeof line,"SETUP: Elo %u | CW +50 / CCW -50",elo); break;
    default: snprintf(line,sizeof line,"%s",state); break;
    }
    oled_clear(&screens,OLED_3);
    oled_text(&screens,OLED_3,0,0,line);
    snprintf(line,sizeof line,"WARNINGS: %s",warning);
    oled_text(&screens,OLED_3,0,12,line);
    oled_text(&screens,OLED_3,0,24,"MESSAGES:");
    oled_text(&screens,OLED_3,0,36,message);
    if (screen == FAILED && ack_late) {
        snprintf(line,sizeof line,"Jetson event ACK late");
    } else if (screen == SETUP_RETRY) {
        snprintf(line,sizeof line,"Press Button 1 to recheck setup");
    } else if (screen == SETUP) {
        snprintf(line,sizeof line,"Press knob to confirm setup");
    } else if (queen_pawn_squares[0]) {
        snprintf(line,sizeof line,"Pawn plays queen%s",queen_pawn_squares);
    } else if (screen == WHITE || screen == ROBOT || screen == CHECK_WHITE || screen == FINISHED) {
        static const int points[] = {1,3,3,5,9};
        int score = 0;
        for (unsigned i=0;i<5;++i) score += (taken[i+5]-taken[i])*points[i];
        snprintf(line,sizeof line,"Move %u | Elo %u | White score %+d",move,elo,score);
    } else {
        line[0]='\0';
    }
    oled_text(&screens,OLED_3,0,48,line);
    oled_refresh(&screens,OLED_3);
}
