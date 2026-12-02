#pragma once
#include <stdint.h>

enum { GAME_VERSION=2, GAME_COMMAND=0x350, GAME_COMMAND_ACK, GAME_EVENT, GAME_EVENT_ACK };
/* moteus uses the low byte of the CAN identifier for the destination. */
#define GAME_ID_CLEAR_OF_SERVOS(id) (((id)&0xffU)>2U && ((id)&0xffU)!=0x7fU && ((id)&0xffU)!=0xffU)
_Static_assert(GAME_ID_CLEAR_OF_SERVOS(GAME_COMMAND) && GAME_ID_CLEAR_OF_SERVOS(GAME_COMMAND_ACK) &&
               GAME_ID_CLEAR_OF_SERVOS(GAME_EVENT) && GAME_ID_CLEAR_OF_SERVOS(GAME_EVENT_ACK),
               "Game identifiers must avoid the host, QDD100 IDs 1/2, and moteus broadcast");
enum { CMD_CONNECT=1, CMD_BOARD_LOCKED, CMD_USER_TURN, CMD_ILLEGAL, CMD_BAD_SETUP,
       CMD_MOVE, CMD_GAME_OVER, CMD_FAULT, CMD_METRICS, CMD_NEW_GAME };
enum { EVT_SETUP=1, EVT_END_TURN, EVT_DONE, EVT_FAULT, EVT_NEW_GAME };
enum { ACK_OK=0, ACK_BUSY, ACK_INVALID, ACK_FAULT };
enum { ERR_NONE, ERR_QDD, ERR_PCB_ACK, ERR_JETSON, ERR_Z, ERR_WRIST, ERR_VISION,
       ERR_ENGINE, ERR_CALIBRATION, ERR_PROTOCOL, ERR_POSITION };

static inline uint16_t read_u16(const uint8_t *p) { return (uint16_t)(p[0] | (uint16_t)p[1] << 8); }
static inline void write_u16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v >> 8); }
