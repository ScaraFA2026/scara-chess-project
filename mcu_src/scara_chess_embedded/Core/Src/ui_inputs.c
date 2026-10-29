#include "ui_inputs.h"
#include <limits.h>
#include <string.h>

static uint16_t selection(uint16_t selected) {
    return selected & (UI_INPUTS_DIGITAL_MASK | UI_INPUTS_ROTARY);
}

static void reseed(ui_inputs_t *u, uint8_t levels, uint8_t ab,
                   uint16_t selected, uint32_t now) {
    u->snapshot.selected = selection(selected);
    u->snapshot.raw_levels = levels & (uint8_t)u->snapshot.selected;
    u->snapshot.stable_levels = u->snapshot.raw_levels;
    u->snapshot.pressed = 0;
    u->snapshot.released = 0;
    u->snapshot.rotary_delta = 0;
    u->candidate = u->snapshot.raw_levels;
    u->previous_ab = ab & 3U;
    u->quarter_steps = 0;
    u->last_sample_ms = now;
    for (unsigned i = 0; i < 8; ++i)
        u->changed_ms[i] = now;
}

void ui_inputs_init(ui_inputs_t *u, uint8_t levels, uint8_t ab,
                    uint16_t selected, uint8_t active_low, uint32_t now) {
    if (!u)
        return;
    memset(u, 0, sizeof(*u));
    u->active_low = active_low;
    reseed(u, levels, ab, selected, now);
    u->initialized = true;
}

static void increment_counter(uint32_t *counter) {
    if (*counter < UINT32_MAX)
        ++*counter;
}

static void detent(ui_inputs_t *u, int direction) {
    if ((direction > 0 && u->snapshot.rotary_count == INT32_MAX) ||
        (direction < 0 && u->snapshot.rotary_count == INT32_MIN))
        u->snapshot.saturated = true;
    else
        u->snapshot.rotary_count += direction;
    if ((direction > 0 && u->snapshot.rotary_delta == INT32_MAX) ||
        (direction < 0 && u->snapshot.rotary_delta == INT32_MIN))
        u->snapshot.saturated = true;
    else
        u->snapshot.rotary_delta += direction;
}

static void rotary_sample(ui_inputs_t *u, uint8_t ab) {
    /* Adapted from Nibbone's filtered rotary encoder PCB test:
     * origin/chud_ai_branch, commit 23f9d7da95d1fe7d3f071d7f21391535e02a8317,
     * mcu_src/scara_chess_embedded/PCB_TESTS/src/rotary_test.c.
     * Index is old AB followed by new AB. A-leading-B is positive; this is a
     * software sign convention, not a verified physical CW wiring assertion. */
    static const int8_t transition[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };
    if ((ab ^ u->previous_ab) == 3U) {
        u->quarter_steps = 0;
        increment_counter(&u->snapshot.illegal_transitions);
    } else {
        u->quarter_steps += transition[(u->previous_ab << 2) | ab];
    }
    u->previous_ab = ab;
    if (ab == 3U) {
        if (u->quarter_steps == 4)
            detent(u, 1);
        else if (u->quarter_steps == -4)
            detent(u, -1);
        u->quarter_steps = 0;
    }
}

void ui_inputs_sample(ui_inputs_t *u, uint8_t levels, uint8_t ab,
                      uint16_t selected, uint32_t now) {
    if (!u || !u->initialized)
        return;
    selected = selection(selected);
    ab &= 3U;
    if (selected != u->snapshot.selected) {
        reseed(u, levels, ab, selected, now);
        return;
    }
    uint32_t elapsed = now - u->last_sample_ms;
    if (!elapsed)
        return;
    u->last_sample_ms = now;
    u->snapshot.raw_levels = levels & (uint8_t)selected;
    if (elapsed > 1U) {
        increment_counter(&u->snapshot.missed_samples);
        u->quarter_steps = 0;
        u->previous_ab = ab;
        u->candidate = u->snapshot.raw_levels;
        for (unsigned i = 0; i < 8; ++i)
            u->changed_ms[i] = now;
        return;
    }
    for (unsigned i = 0; i < 8; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        if (!(selected & bit))
            continue;
        bool level = (u->snapshot.raw_levels & bit) != 0;
        if (((u->candidate & bit) != 0) != level) {
            u->candidate ^= bit;
            u->changed_ms[i] = now;
        }
        if (((u->snapshot.stable_levels & bit) != 0) != level &&
            now - u->changed_ms[i] >= UI_INPUTS_DEBOUNCE_MS) {
            u->snapshot.stable_levels ^= bit;
            if (((u->snapshot.stable_levels ^ u->active_low) & bit) != 0)
                u->snapshot.pressed |= bit;
            else
                u->snapshot.released |= bit;
        }
    }
    if (selected & UI_INPUTS_ROTARY)
        rotary_sample(u, ab);
}

void ui_inputs_take(ui_inputs_t *u, ui_inputs_snapshot_t *snapshot) {
    if (!u || !snapshot || !u->initialized)
        return;
    *snapshot = u->snapshot;
    u->snapshot.pressed = 0;
    u->snapshot.released = 0;
    u->snapshot.rotary_delta = 0;
}
