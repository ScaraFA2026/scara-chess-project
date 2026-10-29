#include "app_game.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

static app_game_environment_t ready_environment(void) {
    app_game_environment_t environment = {true, true, true, true, false, MOTION_OK};
    return environment;
}

static uint32_t event(app_game_t *g, app_game_event_t e, int32_t arg, motion_result_t result) {
    uint32_t actions = UINT32_MAX;
    assert(app_game_event(g, e, arg, &actions) == result);
    return actions;
}

static void setup_ready(app_game_t *g) {
    app_game_environment_t environment = ready_environment();
    app_game_init(g);
    assert(g->state == APP_GAME_BOOT && g->difficulty == 1 && !app_game_can_dispatch(g));
    assert(app_game_update(g, &environment) == APP_GAME_ACTION_CHANGED);
    assert(g->state == APP_GAME_SETUP);
    assert(app_game_update(g, &environment) == APP_GAME_ACTION_CHANGED);
    assert(g->state == APP_GAME_DIFFICULTY && app_game_setup_ready(g));
    assert(event(g, APP_GAME_EVENT_CONFIRM, 0, MOTION_OK) & APP_GAME_ACTION_DIFFICULTY);
    assert(g->state == APP_GAME_READY && !g->environment.armed && !app_game_can_dispatch(g));
}

static void start_game(app_game_t *g) {
    setup_ready(g);
    app_game_environment_t environment = ready_environment();
    environment.armed = true;
    assert(app_game_update(g, &environment) == APP_GAME_ACTION_NONE);
    assert(event(g, APP_GAME_EVENT_START, 0, MOTION_OK) == APP_GAME_ACTION_CHANGED);
    assert(g->state == APP_GAME_PLAYING && app_game_can_dispatch(g));
}

static void test_setup_and_local_controls(void) {
    app_game_t g;
    app_game_init(&g);
    app_game_environment_t environment = {0};
    assert(app_game_update(&g, &environment) == APP_GAME_ACTION_CHANGED);
    for (unsigned i = 0; i < 4; ++i) {
        environment = ready_environment();
        switch (i) {
        case 0: environment.configured = false; break;
        case 1: environment.drivers_ready = false; break;
        case 2: environment.referenced = false; break;
        default: environment.host_connected = false; break;
        }
        assert(app_game_update(&g, &environment) == APP_GAME_ACTION_NONE);
        assert(!app_game_setup_ready(&g) && g.state == APP_GAME_SETUP);
        assert(event(&g, APP_GAME_EVENT_BUTTON, 0, MOTION_INVALID) == APP_GAME_ACTION_NONE);
        assert(event(&g, APP_GAME_EVENT_START, 0, MOTION_INVALID) == APP_GAME_ACTION_NONE);
    }
    setup_ready(&g);
    assert(event(&g, APP_GAME_EVENT_BUTTON, 0, MOTION_UNHOMED) == APP_GAME_ACTION_NONE);
    assert(g.state == APP_GAME_READY && !g.environment.armed);
    assert(event(&g, APP_GAME_EVENT_ROTATE, -1, MOTION_OK) & APP_GAME_ACTION_DIFFICULTY);
    assert(g.state == APP_GAME_DIFFICULTY && g.difficulty == 3);
    assert(event(&g, APP_GAME_EVENT_ROTATE, 1, MOTION_OK) & APP_GAME_ACTION_DIFFICULTY);
    assert(g.difficulty == 1);
    event(&g, APP_GAME_EVENT_ROTATE, INT32_MIN, MOTION_OK);
    assert(g.difficulty >= 1 && g.difficulty <= 3);
    event(&g, APP_GAME_EVENT_ROTATE, INT32_MAX, MOTION_OK);
    assert(g.difficulty >= 1 && g.difficulty <= 3);
    for (int32_t level = 1; level <= 3; ++level) {
        event(&g, APP_GAME_EVENT_SELECT_DIFFICULTY, level, MOTION_OK);
        assert(g.difficulty == (unsigned)level);
    }
    assert(event(&g, APP_GAME_EVENT_SELECT_DIFFICULTY, 0, MOTION_INVALID) == 0);
    assert(event(&g, APP_GAME_EVENT_SELECT_DIFFICULTY, 4, MOTION_INVALID) == 0);
    assert(event(&g, APP_GAME_EVENT_BUTTON, 0, MOTION_OK) & APP_GAME_ACTION_DIFFICULTY);
    assert(g.state == APP_GAME_READY);
    assert(event(&g, APP_GAME_EVENT_CONFIRM, 0, MOTION_OK) == 0);
    assert(event(&g, APP_GAME_EVENT_ROTATE, 0, MOTION_OK) == 0);
    assert(g.state == APP_GAME_READY);
    environment = ready_environment();
    environment.armed = true;
    app_game_update(&g, &environment);
    assert(g.state == APP_GAME_READY && !app_game_can_dispatch(&g));
    event(&g, APP_GAME_EVENT_BUTTON, 0, MOTION_OK);
    assert(g.state == APP_GAME_PLAYING);
    assert(event(&g, APP_GAME_EVENT_BUTTON, 0, MOTION_OK) & APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_PAUSED);
    assert(event(&g, APP_GAME_EVENT_BUTTON, 0, MOTION_INVALID) == 0);
}

static void test_children_and_retries(void) {
    app_game_t g;
    start_game(&g);
    assert(event(&g, APP_GAME_EVENT_START, 0, MOTION_BUSY) == 0);
    assert(event(&g, APP_GAME_EVENT_CHILD_COMPLETE, 0, MOTION_INVALID) == 0);
    for (unsigned move = 0; move < 2; ++move) {
        event(&g, APP_GAME_EVENT_CHILD_STARTED, 0, MOTION_OK);
        assert(g.state == APP_GAME_CHILD_BUSY && !app_game_can_dispatch(&g));
        assert(event(&g, APP_GAME_EVENT_CHILD_STARTED, 0, MOTION_BUSY) == 0);
        assert(event(&g, APP_GAME_EVENT_SELECT_DIFFICULTY, 2, MOTION_BUSY) == 0);
        assert(event(&g, APP_GAME_EVENT_START, 0, MOTION_BUSY) == 0);
        assert(event(&g, APP_GAME_EVENT_GAME_OVER, 0, MOTION_BUSY) == 0);
        event(&g, APP_GAME_EVENT_CHILD_COMPLETE, 0, MOTION_OK);
        assert(g.state == APP_GAME_PLAYING && app_game_can_dispatch(&g));
        assert(event(&g, APP_GAME_EVENT_CHILD_COMPLETE, 0, MOTION_INVALID) == 0);
    }
    assert(event(&g, APP_GAME_EVENT_GAME_OVER, 0, MOTION_OK) & APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_GAME_OVER && !app_game_can_dispatch(&g));
    assert(event(&g, APP_GAME_EVENT_GAME_OVER, 0, MOTION_OK) == 0);
    assert(event(&g, APP_GAME_EVENT_START, 0, MOTION_INVALID) == 0);
    assert(event(&g, APP_GAME_EVENT_RESET, 0, MOTION_OK) & APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_SETUP);
    app_game_environment_t environment = ready_environment();
    app_game_update(&g, &environment);
    assert(g.state == APP_GAME_DIFFICULTY);
}

static void test_loss_and_pause(void) {
    for (unsigned busy = 0; busy < 2; ++busy)
        for (unsigned lost = 0; lost < 5; ++lost) {
            app_game_t g;
            start_game(&g);
            if (busy)
                event(&g, APP_GAME_EVENT_CHILD_STARTED, 0, MOTION_OK);
            app_game_environment_t environment = ready_environment();
            environment.armed = true;
            switch (lost) {
            case 0: environment.configured = false; break;
            case 1: environment.drivers_ready = false; break;
            case 2: environment.referenced = false; break;
            case 3: environment.host_connected = false; break;
            default: environment.armed = false; break;
            }
            assert(app_game_update(&g, &environment) & APP_GAME_ACTION_STOP);
            assert(g.state == APP_GAME_PAUSED && !app_game_can_dispatch(&g));
            assert(app_game_update(&g, &environment) == 0);
            motion_result_t rejected = lost < 2 ? MOTION_NOT_CONFIGURED :
                                       lost == 3 ? MOTION_COMM : MOTION_UNHOMED;
            assert(event(&g, APP_GAME_EVENT_RESUME, 0, rejected) == 0);
            environment = ready_environment();
            environment.armed = true;
            assert(app_game_update(&g, &environment) == 0);
            assert(g.state == APP_GAME_PAUSED && !app_game_can_dispatch(&g));
            assert(event(&g, APP_GAME_EVENT_CHILD_COMPLETE, 0, MOTION_INVALID) == 0);
            event(&g, APP_GAME_EVENT_RESUME, 0, MOTION_OK);
            assert(g.state == APP_GAME_PLAYING && app_game_can_dispatch(&g));
        }
    app_game_t g;
    start_game(&g);
    event(&g, APP_GAME_EVENT_CHILD_STARTED, 0, MOTION_OK);
    assert(event(&g, APP_GAME_EVENT_PAUSE, 0, MOTION_OK) & APP_GAME_ACTION_STOP);
    assert(event(&g, APP_GAME_EVENT_PAUSE, 0, MOTION_OK) == 0);
    assert(event(&g, APP_GAME_EVENT_STOP, 0, MOTION_OK) == APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_PAUSED && !app_game_can_dispatch(&g));
    setup_ready(&g);
    app_game_environment_t environment = ready_environment();
    environment.host_connected = false;
    app_game_update(&g, &environment);
    assert(g.state == APP_GAME_SETUP);
    environment.host_connected = true;
    app_game_update(&g, &environment);
    assert(g.state == APP_GAME_DIFFICULTY); /* Reconfirmation, never auto-start. */
}

static void test_fault_recovery_and_reset(void) {
    for (int32_t reason = MOTION_OK; reason <= MOTION_UNSUPPORTED; ++reason) {
        app_game_t g;
        start_game(&g);
        event(&g, APP_GAME_EVENT_CHILD_STARTED, 0, MOTION_OK);
        assert(event(&g, APP_GAME_EVENT_CHILD_FAILED, reason, MOTION_OK) & APP_GAME_ACTION_STOP);
        motion_result_t expected = reason <= MOTION_BUSY ? MOTION_DEVICE_FAULT : (motion_result_t)reason;
        assert(g.state == APP_GAME_FAULT && g.fault == expected && !app_game_can_dispatch(&g));
        assert(event(&g, APP_GAME_EVENT_RESET, 0, expected) == 0);
        assert(event(&g, APP_GAME_EVENT_BUTTON, 0, expected) == 0);
        assert(event(&g, APP_GAME_EVENT_RECOVER, 0, MOTION_BUSY) == 0);
        app_game_environment_t environment = ready_environment();
        environment.fault = MOTION_COMM;
        assert(app_game_update(&g, &environment) == 0);
        assert(g.fault == expected); /* First fault remains diagnostic cause. */
        assert(event(&g, APP_GAME_EVENT_RECOVER, 0, MOTION_COMM) == 0);
        environment.fault = MOTION_OK;
        assert(app_game_update(&g, &environment) == 0);
        assert(g.state == APP_GAME_FAULT);
        event(&g, APP_GAME_EVENT_RECOVER, 0, MOTION_OK);
        assert(g.state == APP_GAME_SETUP && g.fault == MOTION_OK);
        assert(app_game_update(&g, &environment) == APP_GAME_ACTION_CHANGED);
        assert(g.state == APP_GAME_DIFFICULTY && !app_game_can_dispatch(&g));
    }
    app_game_t g;
    app_game_init(&g);
    app_game_environment_t environment = ready_environment();
    environment.fault = MOTION_STALE;
    assert(app_game_update(&g, &environment) & APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_FAULT && g.fault == MOTION_STALE);
    assert(event(&g, APP_GAME_EVENT_STOP, 0, MOTION_OK) == APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_FAULT);
    start_game(&g);
    event(&g, APP_GAME_EVENT_CHILD_STARTED, 0, MOTION_OK);
    assert(event(&g, APP_GAME_EVENT_RESET, 0, MOTION_OK) & APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_SETUP && !app_game_can_dispatch(&g));
    assert(event(&g, APP_GAME_EVENT_CHILD_COMPLETE, 0, MOTION_INVALID) == 0);
    assert(event(&g, APP_GAME_EVENT_FAULT, MOTION_TIMEOUT, MOTION_OK) & APP_GAME_ACTION_STOP);
    assert(g.state == APP_GAME_FAULT && g.fault == MOTION_TIMEOUT);
}

int main(void) {
    test_setup_and_local_controls();
    test_children_and_retries();
    test_loss_and_pause();
    test_fault_recovery_and_reset();
    app_game_t g;
    app_game_init(&g);
    assert(!app_game_setup_ready(NULL) && !app_game_can_dispatch(NULL));
    app_game_init(NULL);
    assert(app_game_update(NULL, NULL) == 0 && app_game_update(&g, NULL) == 0);
    assert(app_game_event(NULL, APP_GAME_EVENT_START, 0, NULL) == MOTION_INVALID);
    assert(app_game_event(&g, (app_game_event_t)-1, 0, NULL) == MOTION_INVALID);
    assert(app_game_event(&g, APP_GAME_EVENT_START, 1, NULL) == MOTION_INVALID);
    assert(strcmp(app_game_state_name(APP_GAME_CHILD_BUSY), "MOVING") == 0);
    assert(strcmp(app_game_state_name((app_game_state_t)-1), "UNKNOWN") == 0);
    puts("Application/game tests passed: setup, three difficulty choices, external ARM gates, child lifecycle, pause/loss, retries, fault recovery and reset");
    return 0;
}
