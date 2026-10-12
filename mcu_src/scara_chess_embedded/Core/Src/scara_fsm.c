/*
 * ece445_breadboard_demo.h
 *
 *  Created on: Oct 11, 2026
 *      Author: nithin
 */
#include "scara_fsm.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern SPI_HandleTypeDef hspi3;

State_t state = WAIT;
uint8_t rxData[64];

bool waiting_for_pick 	= 0;
bool waiting_for_place 	= 0;
bool waiting_for_homing = 0;

float j0_home			= 0;
float j1_home			= 0;
float ef_dist_home_mm	= 0;

Scara_t* scara;


OledBank oleds;
const char* last_oled_status = NULL;
static uint32_t pending_notification_id = NO_PENDING;

static uint32_t fdcan_dlc_to_len(uint32_t dlc)
{
    static const uint8_t len_table[16] =
        {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    return len_table[dlc & 0xFU];
}

bool FDCAN_PollRx(void)
{
    bool got_any = false;

    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO1_MESSAGE_LOST)) {
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO1_MESSAGE_LOST);
        printf("WARNING: FIFO1 overflowed, a frame was lost\r\n");
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1) > 0U) {
        FDCAN_RxHeaderTypeDef rxHeader;
        uint8_t buf[64];

        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO1, &rxHeader, buf) != HAL_OK) {
            printf("RX fail reading FIFO1\r\n");
            return got_any;
        }
        got_any = true;

        if (rxHeader.IdType != FDCAN_STANDARD_ID) {
            continue;
        }

        uint32_t len = fdcan_dlc_to_len(rxHeader.DataLength);
        printf("MSG RECEIVED! ID: %lu LEN: %lu STATE: %d\r\n",
               rxHeader.Identifier, len, (int)state);

        switch (rxHeader.Identifier) {
        case START_CALIB_ID:
            if (state == WAIT || state == BAD_STATE) {
                state = CALIBRATION;
            }
            break;

        case JOINT_POS_CMD:
            if (state == READY && len >= 24U) {
                memcpy(rxData, buf, len);
                pending_notification_id = NO_PENDING;   /* stop repeating CALIB_DONE */
                state = PICK;
                printf("Accepted joint command -> PICK\r\n");
                return true;   /* leave anything else for the next READY */
            }
            break;

        default:
            break;
        }
    }

    return got_any;
}

HAL_StatusTypeDef CAN_SendStatus(uint32_t can_id)
{
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) {
        return HAL_BUSY;
    }

    FDCAN_TxHeaderTypeDef tx_header = {0};
    tx_header.Identifier          = can_id;
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = FDCAN_DLC_BYTES_1;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_ON;
    tx_header.FDFormat            = FDCAN_FD_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0;

    uint8_t data[1] = {0};
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, data);
}

float convert_to_float(uint8_t* data){
    float value;
    memcpy(&value, data, sizeof(value));
    return value;
}




void OLED_Init(void)
{
    const OledConfig config = {
        .spi = &hspi3,  /* Replace with your OLED SPI handle */

        .cs = {
            { CS_SCREEN1_GPIO_Port, CS_SCREEN1_Pin },
            { CS_SCREEN2_GPIO_Port, CS_SCREEN2_Pin },
            { CS_SCREEN3_GPIO_Port, CS_SCREEN3_Pin },
        },

        .dc = { OLED_DC_GPIO_Port, OLED_DC_Pin },
        .reset = { OLED_RST_GPIO_Port, OLED_RST_Pin },

        .timeout_ms = 50,
    };

    if (oled_init(&oleds, &config) != OLED_OK) {
        Error_Handler();
    }

    last_oled_status = NULL;
}

/* Only redraw when the status changes.
 * This avoids refreshing continuously while polling in WAIT or READY.
 */
void OLED_ShowStatus(const char* status)
{
    if (last_oled_status != NULL &&
        strcmp(last_oled_status, status) == 0) {
        return;
    }

    if (oled_clear(&oleds, APP_OLED) != OLED_OK ||
        oled_text(&oleds, APP_OLED, 0, 0, status) != OLED_OK ||
        oled_refresh(&oleds, APP_OLED) != OLED_OK) {
        Error_Handler();
        return;
    }

    last_oled_status = status;
}

void OLED_ShowPosition(
    const char* title,
    float j0_angle,
    float j1_angle,
    float ef_dist_mm)
{
    char j0_text[40];
    char j1_text[40];
    char ef_text[40];

    snprintf(j0_text, sizeof(j0_text),
             "J0 angle: %.2f", (float)j0_angle);

    snprintf(j1_text, sizeof(j1_text),
             "J1 angle: %.2f", (float)j1_angle);

    snprintf(ef_text, sizeof(ef_text),
             "EF height: %.2f mm", (float)ef_dist_mm);

    /* Coordinates replace the previous status screen. */
    last_oled_status = NULL;

    if (oled_clear(&oleds, APP_OLED) != OLED_OK ||
        oled_text(&oleds, APP_OLED, 0,  0, title) != OLED_OK ||
        oled_text(&oleds, APP_OLED, 0, 14, j0_text) != OLED_OK ||
        oled_text(&oleds, APP_OLED, 0, 28, j1_text) != OLED_OK ||
        oled_text(&oleds, APP_OLED, 0, 42, ef_text) != OLED_OK ||
        oled_refresh(&oleds, APP_OLED) != OLED_OK) {
        Error_Handler();
    }
}
/* Throw away anything stale in FIFO1 (e.g. START_CALIB resends that piled up
 * while calibration was blocking). */
static void FDCAN_FlushFifo1(void)
{
    FDCAN_RxHeaderTypeDef h;
    uint8_t b[64];
    uint32_t n = 0;

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1) > 0U) {
        HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO1, &h, b);
        n++;
    }
    if (n) {
        printf("Flushed %lu stale frame(s) from FIFO1\r\n", n);
    }
}
//NOTE: For Non Block Do I need to keep sending the same thing to the motors on interval??
// Wallahi say it isn't so bruh

void run_fsm(void)
{
    switch (state) {
    case WAIT:

        OLED_ShowStatus("WAITING FOR CONNECTION");
        FDCAN_PollRx();
        break;
    case CALIBRATION:
        OLED_ShowStatus("CALIBRATING");

        if (scara == NULL) {
            scara = scara_init();
            if (scara == NULL) {
                printf("CALIBRATION: scara_init failed\r\n");
                state = BAD_STATE;
                break;
            }
        }

        scara_calibrate(scara);
        FDCAN_FlushFifo1();
        state = READY;
        CAN_SendStatus(CALIB_FINISH_ID);
        pending_notification_id = CALIB_PENDING;
        break;

    case READY:
        OLED_ShowStatus("READY!");
        FDCAN_PollRx();
        if(pending_notification_id == CALIB_PENDING){
        	 CAN_SendStatus(CALIB_FINISH_ID);
        }
        else if(pending_notification_id == JOINT_DONE_PENDING){
        	CAN_SendStatus(JOINT_MOVES_FINISHED);
        }
        break;

    case PICK:
        if (!waiting_for_pick) {
            float j0_angle   = convert_to_float(rxData);
            float j1_angle   = convert_to_float(rxData + 4);
            float ef_dist_mm = convert_to_float(rxData + 8);

            OLED_ShowPosition("PICK POSITION", j0_angle * 360, j1_angle * 360, ef_dist_mm);

            if (!move_to_pos_non_block(scara, j0_angle, j1_angle, ef_dist_mm)) {
                state = BAD_STATE;
                break;
            }
            waiting_for_pick = 1;
        } else {
            if (scara_busy(scara)) return;

            waiting_for_pick = 0;
            if (!pick_peice(scara)) {
                state = BAD_STATE;
                break;
            }
            state = PLACE;
        }
        break;

    case PLACE:
        if (!waiting_for_place) {
            float j0_angle   = convert_to_float(rxData + 12);
            float j1_angle   = convert_to_float(rxData + 16);
            float ef_dist_mm = convert_to_float(rxData + 20);

            OLED_ShowPosition("PLACE POSITION",j0_angle * 360,j1_angle * 360 ,ef_dist_mm * 360);

            move_to_pos_non_block(scara, j0_angle, j1_angle, ef_dist_mm);

            waiting_for_place = 1;
        } else {
            if (scara_busy(scara)) return;

            waiting_for_place = 0;
            if (!place_peice(scara)) state = BAD_STATE;
            state = RETURN_HOME;
        }

        break;

    case RETURN_HOME:
        if (!waiting_for_homing) {
            OLED_ShowPosition(
                "RETURNING HOME",
                j0_home,
                j1_home,
                ef_dist_home_mm
            );

            move_to_pos_non_block(scara, j0_home, j1_home, ef_dist_home_mm);

            waiting_for_homing = 1;
        } else {
            if (scara_busy(scara)) return;

            waiting_for_homing = 0;
            if (!pick_peice(scara)) state = BAD_STATE;
            CAN_SendStatus(JOINT_MOVES_FINISHED);
            state = READY;
        }

        break;

    case BAD_STATE:
    	printf("BAD STATE\n");
        OLED_ShowStatus("ERROR: BAD STATE");
        // TODO: SEND BAD STATE TO JETSON
        CAN_SendStatus(IN_BAD_STATE);
        break;
    default:
        return;
    }
}
