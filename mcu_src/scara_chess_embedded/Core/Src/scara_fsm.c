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
static uint32_t pending_notification_id = 0;

bool FDCAN_PollRx()
{
	//TODO check fifo level before pulling from rx queue
	FDCAN_RxHeaderTypeDef rxHeader;

	HAL_StatusTypeDef res = HAL_FDCAN_GetRxMessage(&hfdcan1,FDCAN_RX_FIFO0,&rxHeader,rxData);


	if (res == HAL_OK)
	{
//		if(rxHeader.Identifier == START_CALIB_ID && (state ==  WAIT || state == BAD_STATE)){
//			state = CALIBRATION;
//		}
//		else if(rxHeader.Identifier == JOINT_POS_CMD && state == READY){
//			state = PICK;
//		}
		printf("MSG RECEIVED! ID: %lu\n",rxHeader.Identifier);
	}
	else if(res == HAL_ERROR)
	{
		FDCAN_ProtocolStatusTypeDef ps;
		FDCAN_ErrorCountersTypeDef ec;
		HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps);
		HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
		printf("LEC=%lu DLEC=%lu BusOff=%lu RxErr=%lu TxErr=%lu\r\n",
			   ps.LastErrorCode, ps.DataLastErrorCode, ps.BusOff,
			   ec.RxErrorCnt, ec.TxErrorCnt);
		printf("No MSG Received b/c error\n");
		return false;
	}
	else{
		printf("No MSG Received \n");
	}

    return true;
}

HAL_StatusTypeDef CAN_SendRTR(uint32_t can_id)
{
    if (can_id > 0x7FFU) {
        return HAL_ERROR;
    }

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) {
        return HAL_BUSY;
    }

    FDCAN_TxHeaderTypeDef tx_header = {0};

    tx_header.Identifier          = can_id;
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_REMOTE_FRAME;
    tx_header.DataLength          = FDCAN_DLC_BYTES_0;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker      = 0;

    /* Valid pointer for HAL; DLC=0 means no payload is sent. */
    uint8_t unused_data = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan1,
        &tx_header,
        &unused_data
    );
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

//NOTE: For Non Block Do I need to keep sending the same thing to the motors on interval??
// Wallahi say it isn't so bruh

void run_fsm(void)
{
    switch (state) {
    case WAIT:
    	OLED_Init();

        OLED_ShowStatus("WAITING FOR CONNECTION");
        FDCAN_PollRx();
        break;
    case CALIBRATION:
        OLED_ShowStatus("CALIBRATING");
        // TODO: SEND CALIB DONE CMD ON CAN

        scara = scara_init();
        if (!scara) state = BAD_STATE;

        scara_calibrate(scara);
        state = READY;
        CAN_SendRTR(CALIB_FINISH_ID);
        pending_notification_id = CALIB_PENDING;
        break;

    case READY:
        OLED_ShowStatus("READY!");
        FDCAN_PollRx();
        if(pending_notification_id == CALIB_PENDING){
        	 CAN_SendRTR(CALIB_FINISH_ID);
        }
        else if(pending_notification_id == JOINT_DONE_PENDING){
        	CAN_SendRTR(JOINT_MOVES_FINISHED);
        }
        break;

    case PICK:
        if (!waiting_for_pick) {
            float j0_angle   = convert_to_float(rxData);
            float j1_angle   = convert_to_float(rxData + 4);
            float ef_dist_mm = convert_to_float(rxData + 8);

            OLED_ShowPosition("PICK POSITION",j0_angle * 360,j1_angle * 360 ,ef_dist_mm * 360);

            move_to_pos_non_block(scara, j0_angle, j1_angle, ef_dist_mm);

            waiting_for_pick = 1;
            break;
        } else {
            if (scara_busy(scara)) return;

            waiting_for_pick = 0;
            if (!pick_peice(scara)) state = BAD_STATE;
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
            CAN_SendRTR(JOINT_MOVES_FINISHED);
            state = READY;
        }

        break;

    case BAD_STATE:
        OLED_ShowStatus("ERROR: BAD STATE");
        // TODO: SEND BAD STATE TO JETSON
        CAN_SendRTR(IN_BAD_STATE);
        break;
    default:
        return;
    }
}
