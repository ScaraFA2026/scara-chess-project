#ifndef UI_INPUTS_H
#define UI_INPUTS_H

#include <stdbool.h>
#include <stdint.h>

#define UI_INPUTS_DIGITAL_MASK 0xffU
#define UI_INPUTS_ROTARY 0x100U
#define UI_INPUTS_DEBOUNCE_MS 20U

/* Generic digital bits 0..7. The hardware adapter chooses their GPIO mapping
 * and active-low mask. AB encodes rotary A in bit 1, B in bit 0; this decoder
 * expects the 24-detent/24-pulse PEC11R open-contact detent AB=3. */
typedef struct {
    uint8_t raw_levels, stable_levels;
    uint8_t pressed, released; /* Coalesced edges since the preceding take. */
    uint16_t selected;
    int32_t rotary_count, rotary_delta;
    uint32_t missed_samples, illegal_transitions;
    bool saturated; /* Sticky count/delta saturation indication, cleared by init. */
} ui_inputs_snapshot_t;

typedef struct {
    ui_inputs_snapshot_t snapshot;
    uint8_t active_low, candidate, previous_ab;
    int8_t quarter_steps;
    uint32_t changed_ms[8], last_sample_ms;
    bool initialized;
} ui_inputs_t;

/* Concurrency: a single ISR owns sample(). Initialize before enabling that ISR.
 * Foreground must mask that ISR around take() and any subsequent init(). These
 * functions do not create a critical section; neither volatile nor a snapshot
 * copy alone makes the compound state transfer atomic. No HAL calls occur here.
 * Init seeds stable levels from real pins and generates no boot press, including
 * a button held down at boot. Init resets counts and diagnostics. */
void ui_inputs_init(ui_inputs_t *, uint8_t raw_levels, uint8_t ab,
                    uint16_t selected, uint8_t active_low, uint32_t now_ms);
/* Call every 1 ms, with an unsigned wrapping millisecond clock. A repeated time
 * sample is ignored. A gap >1 ms discards rotary partial motion and requires a
 * fresh 20 ms stable candidate before a new button edge. No sampled decoder can
 * reconstruct motion hidden between observations. On any selection change,
 * reseed all inputs from current pins and drop pending edges/delta; the total
 * rotary count and diagnostics survive. Unselected bits are reported as zero. */
void ui_inputs_sample(ui_inputs_t *, uint8_t raw_levels, uint8_t ab,
                      uint16_t selected, uint32_t now_ms);
/* Copy current state and clear pending pressed/released/delta, preserving total
 * counts and diagnostics. Rotary delta counts newly observed detents separately
 * from the saturating total, so it remains useful even at a total-count bound. */
void ui_inputs_take(ui_inputs_t *, ui_inputs_snapshot_t *);

#endif
