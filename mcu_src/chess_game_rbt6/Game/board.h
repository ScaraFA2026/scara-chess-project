#pragma once
#include <stdint.h>
#include <stdbool.h>
typedef enum { OFFLINE, LOCKING, SETUP, CHECK_SETUP, WHITE, CHECK_WHITE, ROBOT, FINISHED, FAILED,
               POSITION_MISMATCH, RECHECK_POSITION, NEW_GAME_WAIT } Screen;
void board_init(void);
void board_tick(void);
bool board_pressed(void);
bool board_encoder_pressed(void);
int board_detents(void);
bool board_receive(unsigned *id, uint8_t *data, unsigned *length);
bool board_send(unsigned id, const uint8_t *data, unsigned length);
uint32_t board_now(void);
void board_display(Screen screen, const char *info, const char *state, unsigned elo,
                   const uint8_t taken[10], uint16_t move, bool ack_late,
                   const char *queen_pawn_squares);
