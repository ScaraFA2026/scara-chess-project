#ifndef APP_RUNTIME_H
#define APP_RUNTIME_H
#include "control_types.h"
typedef struct {
    uint32_t selected, stage, raw_inputs, stable_inputs;
    int32_t rotary_count;
    uint32_t max_loop_us, max_gap_us, loop_overruns, rx_lost, tx_dropped;
    uint32_t malformed, duplicates, rejected, active_id;
    uint32_t feedback_age[2], component_result[21], encoder_raw[2];
    uint32_t fault, armed, configuration_bits, sequence_stage;
    uint32_t motor_rx[2], motor_bad_rx[2], motor_mode[2], motor_fault[2];
    uint32_t game_state, difficulty, input_missed_samples, input_illegal_transitions;
    uint32_t rotation_valid, input_saturated;
} app_diagnostics_t;
extern volatile app_diagnostics_t app_diagnostics;
void app_init(void);
void app_tick(void);
void app_inputs_sample_1ms(void);
void app_emergency_halt(void);
#endif
