#include "ui_inputs.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

static void samples(ui_inputs_t *u, uint8_t levels, uint8_t ab, unsigned count, uint32_t *now) {
    for (unsigned i = 0; i < count; ++i)
        ui_inputs_sample(u, levels, ab, u->snapshot.selected, ++*now);
}

static void turn(ui_inputs_t *u, int direction, uint32_t *now) {
    static const uint8_t positive[] = {1, 0, 2, 3};
    static const uint8_t negative[] = {2, 0, 1, 3};
    const uint8_t *ab = direction > 0 ? positive : negative;
    for (unsigned i = 0; i < 4; ++i)
        samples(u, u->snapshot.raw_levels, ab[i], 1, now);
}

static void test_buttons(void) {
    ui_inputs_t u;
    ui_inputs_snapshot_t s;
    uint32_t now = 0;
    /* Three active-low buttons and a software-selected active-high rocker. */
    ui_inputs_init(&u, 7, 3, 15, 7, now);
    samples(&u, 7, 3, 40, &now);
    ui_inputs_take(&u, &s);
    assert(s.raw_levels == 7 && s.stable_levels == 7 && !s.pressed && !s.released);
    samples(&u, 6, 3, 5, &now);
    samples(&u, 7, 3, 2, &now);
    samples(&u, 6, 3, 20, &now);
    ui_inputs_take(&u, &s);
    assert(s.raw_levels == 6 && s.stable_levels == 7 && !s.pressed);
    samples(&u, 6, 3, 1, &now);
    ui_inputs_take(&u, &s);
    assert(s.stable_levels == 6 && s.pressed == 1 && !s.released);
    samples(&u, 6, 3, 100, &now);
    ui_inputs_take(&u, &s);
    assert(!s.pressed && !s.released); /* A held button cannot repeat. */
    samples(&u, 7, 3, 21, &now);
    samples(&u, 15, 3, 21, &now);
    ui_inputs_take(&u, &s);
    assert(s.pressed == 8 && s.released == 1 && s.stable_levels == 15);
    samples(&u, 8, 3, 21, &now);
    samples(&u, 15, 3, 21, &now);
    ui_inputs_take(&u, &s);
    assert(s.pressed == 7 && s.released == 7); /* Coalesced complete clicks. */
    ui_inputs_take(&u, &s);
    assert(!s.pressed && !s.released);

    /* Held at boot seeds the actual state; only the later release is an edge. */
    ui_inputs_init(&u, 0, 3, 1, 1, now);
    samples(&u, 0, 3, 30, &now);
    ui_inputs_take(&u, &s);
    assert(!s.pressed && !s.released && s.stable_levels == 0);
    samples(&u, 1, 3, 21, &now);
    ui_inputs_take(&u, &s);
    assert(!s.pressed && s.released == 1);
}

static void test_wrap_and_missing_samples(void) {
    ui_inputs_t u;
    ui_inputs_snapshot_t s;
    uint32_t now = UINT32_MAX - 10;
    ui_inputs_init(&u, 1, 3, 1 | UI_INPUTS_ROTARY, 1, now);
    samples(&u, 0, 3, 21, &now);
    ui_inputs_take(&u, &s);
    assert(s.pressed == 1 && s.missed_samples == 0);
    samples(&u, 1, 3, 5, &now);
    now += 1000;
    ui_inputs_sample(&u, 1, 3, 1 | UI_INPUTS_ROTARY, now);
    ui_inputs_take(&u, &s);
    assert(!s.released && s.stable_levels == 0 && s.missed_samples == 1);
    samples(&u, 1, 3, 19, &now);
    ui_inputs_take(&u, &s);
    assert(!s.released);
    samples(&u, 1, 3, 1, &now);
    ui_inputs_take(&u, &s);
    assert(s.released == 1);
    samples(&u, 1, 1, 1, &now);
    samples(&u, 1, 0, 1, &now);
    now += 10;
    ui_inputs_sample(&u, 1, 2, 1 | UI_INPUTS_ROTARY, now);
    samples(&u, 1, 3, 1, &now);
    ui_inputs_take(&u, &s);
    assert(!s.rotary_count && !s.rotary_delta && s.missed_samples == 2);
    turn(&u, 1, &now);
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == 1 && s.rotary_delta == 1);
    ui_inputs_sample(&u, 0, 0, u.snapshot.selected, now);
    assert(u.snapshot.raw_levels == 1 && u.previous_ab == 3); /* Same timestamp ignored. */
}

static void test_rotary(void) {
    ui_inputs_t u;
    ui_inputs_snapshot_t s;
    uint32_t now = 0;
    ui_inputs_init(&u, 0, 3, UI_INPUTS_ROTARY, 0, now);
    turn(&u, 1, &now);
    turn(&u, 1, &now);
    turn(&u, -1, &now);
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == 1 && s.rotary_delta == 1 && !s.illegal_transitions);
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == 1 && !s.rotary_delta);
    /* Bounce on each contact reverses the partial step and cancels exactly. */
    const uint8_t bounce[] = {1, 3, 1, 0, 1, 0, 2, 0, 2, 3, 2, 3};
    for (unsigned i = 0; i < sizeof(bounce); ++i)
        samples(&u, 0, bounce[i], 1, &now);
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == 2 && s.rotary_delta == 1);
    /* Reverse halfway, return to the same detent, then make one reverse turn. */
    const uint8_t reverse[] = {1, 0, 1, 3, 2, 0, 1, 3};
    for (unsigned i = 0; i < sizeof(reverse); ++i)
        samples(&u, 0, reverse[i], 1, &now);
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == 1 && s.rotary_delta == -1);
    const uint8_t illegal[] = {1, 2, 3};
    for (unsigned i = 0; i < sizeof(illegal); ++i)
        samples(&u, 0, illegal[i], 1, &now);
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == 1 && !s.rotary_delta && s.illegal_transitions == 1);
    for (unsigned i = 0; i < 100; ++i) {
        turn(&u, 1, &now);
        turn(&u, -1, &now);
    }
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == 1 && !s.rotary_delta);
    /* Boot between detents cannot invent a complete turn. */
    ui_inputs_init(&u, 0, 0, UI_INPUTS_ROTARY, 0, now);
    samples(&u, 0, 2, 1, &now);
    samples(&u, 0, 3, 1, &now);
    assert(!u.snapshot.rotary_count);
}

static void test_selection_and_saturation(void) {
    ui_inputs_t u;
    ui_inputs_snapshot_t s;
    uint32_t now = 0;
    ui_inputs_init(&u, 1, 3, 1 | UI_INPUTS_ROTARY, 1, now);
    samples(&u, 0, 3, 21, &now);
    turn(&u, 1, &now);
    assert(u.snapshot.pressed && u.snapshot.rotary_delta == 1);
    ui_inputs_sample(&u, 0, 3, 0, ++now);
    ui_inputs_take(&u, &s);
    assert(!s.pressed && !s.released && !s.raw_levels && !s.stable_levels &&
           s.rotary_count == 1 && !s.rotary_delta);
    turn(&u, 1, &now);
    assert(u.snapshot.rotary_count == 1);
    ui_inputs_sample(&u, 0, 3, 1 | UI_INPUTS_ROTARY, ++now);
    samples(&u, 0, 3, 21, &now);
    ui_inputs_take(&u, &s);
    assert(!s.pressed && !s.released); /* Re-enabling a held input is not a press. */
    turn(&u, -1, &now);
    assert(u.snapshot.rotary_count == 0);
    ui_inputs_take(&u, &s);
    assert(s.rotary_delta == -1);

    u.snapshot.rotary_count = INT32_MAX;
    u.snapshot.rotary_delta = INT32_MAX;
    turn(&u, 1, &now);
    assert(u.snapshot.rotary_count == INT32_MAX && u.snapshot.rotary_delta == INT32_MAX &&
           u.snapshot.saturated);
    ui_inputs_take(&u, &s);
    turn(&u, 1, &now);
    ui_inputs_take(&u, &s);
    assert(s.rotary_count == INT32_MAX && s.rotary_delta == 1 && s.saturated);
    turn(&u, -1, &now);
    assert(u.snapshot.rotary_count == INT32_MAX - 1 && u.snapshot.rotary_delta == -1);
    u.snapshot.rotary_count = INT32_MIN;
    u.snapshot.rotary_delta = INT32_MIN;
    turn(&u, -1, &now);
    assert(u.snapshot.rotary_count == INT32_MIN && u.snapshot.rotary_delta == INT32_MIN);
    u.snapshot.illegal_transitions = UINT32_MAX;
    samples(&u, 0, 0, 1, &now);
    assert(u.snapshot.illegal_transitions == UINT32_MAX);
    u.snapshot.missed_samples = UINT32_MAX;
    now += 5;
    ui_inputs_sample(&u, 0, 3, u.snapshot.selected, now);
    assert(u.snapshot.missed_samples == UINT32_MAX);
}

int main(void) {
    test_buttons();
    test_wrap_and_missing_samples();
    test_rotary();
    test_selection_and_saturation();
    ui_inputs_t u;
    ui_inputs_snapshot_t s;
    memset(&u, 0, sizeof(u));
    memset(&s, 0, sizeof(s));
    ui_inputs_sample(&u, 0, 0, 0, 0);
    ui_inputs_take(&u, &s);
    ui_inputs_init(NULL, 0, 0, 0, 0, 0);
    ui_inputs_sample(NULL, 0, 0, 0, 0);
    ui_inputs_take(NULL, &s);
    ui_inputs_take(&u, NULL);
    assert(!u.initialized);
    puts("UI input tests passed: 20ms debounce, held boot, wrap, missing samples, rotary bounce/reversal/illegal steps, selection reseed and saturation");
    return 0;
}
