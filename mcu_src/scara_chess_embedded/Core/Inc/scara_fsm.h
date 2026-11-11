#ifndef INC_SCARA_FSM_H_
#define INC_SCARA_FSM_H_
#include <stdbool.h>
#include <stdint.h>
/* Absolute homed QDD output revolutions, absolute mm down from startup lift
 * zero, and relative magnet degrees. Return-home does not unwind rotation. */
typedef struct {
    float pick_j0_rev, pick_j1_rev, pick_depth_mm;
    float place_j0_rev, place_j1_rev, place_depth_mm;
    float rotation_deg;
} MotionCommand_t;
typedef enum {
    FSM_WAIT, FSM_HOMING, FSM_READY, FSM_RAISE_START, FSM_MOVE_PICK,
    FSM_PICKUP, FSM_MOVE_PLACE, FSM_PLACE, FSM_RETURN_HOME, FSM_BAD_STATE
} State_t;
void scara_fsm_init(void);
void run_fsm(void); /* Continuous foreground service, no blocking wait. */
void scara_fsm_tick(void); /* SysTick; no SPI/CAN/logging. */
bool scara_fsm_submit(const MotionCommand_t *command);
void scara_fsm_halt(void);
State_t scara_fsm_state(void);
const char *scara_fsm_error(void);
#endif
