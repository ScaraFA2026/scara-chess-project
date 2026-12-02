#pragma once
#include <stdint.h>
#include <stdbool.h>
typedef enum { OFFLINE, LOCKING, SETUP, CHECK_SETUP, WHITE, CHECK_WHITE, ROBOT, FINISHED, FAILED,
               POSITION_MISMATCH, RECHECK_POSITION, NEW_GAME_WAIT, SETUP_RETRY } Screen;
void board_init(void);
void board_tick(void);
typedef enum { KNOB_NONE, KNOB_CLICK, KNOB_HOLD } KnobGesture;
KnobGesture board_knob_gesture(Screen screen, bool enabled);
bool board_turn_pressed(bool enabled);
int board_detents(void);
bool board_receive(unsigned *id, uint8_t *data, unsigned *length);
bool board_send(unsigned id, const uint8_t *data, unsigned length);
uint32_t board_now(void);
void board_display(Screen screen, const char *info, const char *state, unsigned elo,
                   const uint8_t taken[10], uint16_t move, bool ack_late,
                   const char *queen_pawn_squares);
