#ifndef PCB_QDD_BUS_H
#define PCB_QDD_BUS_H
#include "moteus.h"
/* Shared, validated one-request-at-a-time transport from the existing QDD test.
 * STOP supersedes any outstanding reply. Only the addressed motor is accepted.
 * Caller initializes CAN/motor and must not run both motion tests concurrently. */
bool qdd_bus_faulted(void);
HAL_StatusTypeDef qdd_bus_query(moteus_motor_t *motor);
HAL_StatusTypeDef qdd_bus_stop(moteus_motor_t *motor);
HAL_StatusTypeDef qdd_bus_position(moteus_motor_t *motor, const moteus_position_cmd_t *cmd);
#endif
