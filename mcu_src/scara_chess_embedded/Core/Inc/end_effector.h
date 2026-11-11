#ifndef INC_END_EFFECTOR_H_
#define INC_END_EFFECTOR_H_

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

#include "end_effector_config.h"

typedef enum {
    EF_OK, EF_CONFIG_ERROR, EF_SPI_ERROR, EF_INPUT_ERROR,
    EF_DRIVER_ERROR, EF_TIMER_ERROR, EF_DEADLINE_ERROR, EF_HALTED
} EndEffectorError_t;

typedef struct EndEffector EndEffector_t;

/* One physical assembly. Init configures BOTH drivers, leaves them disabled,
 * turns the magnet off and records the NEMA 17 startup position as height 0.
 * The legacy arguments select SPI3 and TIM1_CH1; rotation uses TIM3_CH2.
 * Repeated init while owned is rejected. Destroy before reinitializing. */
EndEffector_t *end_effector_init(SPI_HandleTypeDef *spi_bus,
                               TIM_HandleTypeDef *lift_timer, uint32_t step_ch);

/* Service in foreground at least every 20 ms. tick() belongs in SysTick and
 * performs no SPI/logging. TIM1/TIM3 IRQs count pulses, never issue bus traffic. */
void end_effector_run(EndEffector_t *ef);
void end_effector_tick(void);

/* Nonblocking commands: true means accepted, not completed. Busy commands are
 * rejected. move_z preserves the original signed displacement API; move_to_height
 * uses absolute depth, rounding the target once to avoid return-position drift. */
bool end_effector_move_z(EndEffector_t *ef, float delta_mm);
bool end_effector_move_to_height(EndEffector_t *ef, float depth_mm);
bool end_effector_rotate(EndEffector_t *ef, float delta_degrees);

/* Lower -> magnet on -> 500 ms dwell -> raise -> relative rotation.
 * Rotation starts only after the piece has been lifted to carry_depth_mm. */
bool end_effector_pickup(EndEffector_t *ef, float pickup_depth_mm,
                         float carry_depth_mm, float rotation_delta_degrees);
/* Lower -> magnet off -> 5000 ms dwell -> raise. Does not reset rotation. */
bool end_effector_place(EndEffector_t *ef, float place_depth_mm,
                        float return_depth_mm);

/* Immediate magnet commands for callers that implement their own dwell.
 * Explicit demagnetize is permitted after a fault/halt when idle. */
bool end_effector_magnetize(EndEffector_t *ef);
bool end_effector_demagnetize(EndEffector_t *ef);
bool end_effector_magnet_is_on(const EndEffector_t *ef);

/* check_busy also services the foreground loop for legacy polling callers.
 * Completion is success only if end_effector_error() is EF_OK. */
bool end_effector_check_busy(EndEffector_t *ef);
EndEffectorError_t end_effector_error(const EndEffector_t *ef);
float end_effector_height(const EndEffector_t *ef);
float end_effector_rotation(const EndEffector_t *ef); /* net commanded degrees */

/* Stops both motors, preserves magnet state and healthy holding torque, latches
 * EF_HALTED. Reset/reinitialize with a manually established lift zero to retry. */
void end_effector_halt(EndEffector_t *ef);
/* Destruction disables motors and magnet. block waits with bounded motion
 * deadlines. The caller must support/remove a held piece before destruction. */
bool end_effector_destroy(EndEffector_t *ef, bool block);

#endif
