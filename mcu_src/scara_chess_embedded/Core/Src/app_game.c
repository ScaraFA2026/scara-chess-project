#include "app_game.h"
#include <string.h>

static bool active(const app_game_t *g) {
    return g->state == APP_GAME_PLAYING || g->state == APP_GAME_CHILD_BUSY;
}

static uint32_t set_state(app_game_t *g, app_game_state_t state) {
    if (g->state == state)
        return APP_GAME_ACTION_NONE;
    g->state = state;
    return APP_GAME_ACTION_CHANGED;
}

static motion_result_t fault_reason(int32_t reason) {
    if (reason <= MOTION_BUSY || reason > MOTION_UNSUPPORTED)
        return MOTION_DEVICE_FAULT;
    return (motion_result_t)reason;
}

static uint32_t latch_fault(app_game_t *g, motion_result_t reason) {
    if (g->state == APP_GAME_FAULT)
        return APP_GAME_ACTION_NONE;
    g->fault = reason;
    return set_state(g, APP_GAME_FAULT) | APP_GAME_ACTION_STOP;
}

void app_game_init(app_game_t *g) {
    if (!g)
        return;
    memset(g, 0, sizeof(*g));
    g->difficulty = 1;
}

bool app_game_setup_ready(const app_game_t *g) {
    return g && g->environment.configured && g->environment.drivers_ready &&
           g->environment.referenced && g->environment.host_connected &&
           g->environment.fault == MOTION_OK && g->fault == MOTION_OK;
}

bool app_game_can_dispatch(const app_game_t *g) {
    return g && g->state == APP_GAME_PLAYING && app_game_setup_ready(g) &&
           g->environment.armed;
}

uint32_t app_game_update(app_game_t *g, const app_game_environment_t *environment) {
    if (!g || !environment)
        return APP_GAME_ACTION_NONE;
    g->environment = *environment;
    if (environment->fault != MOTION_OK)
        return latch_fault(g, fault_reason(environment->fault));
    if (g->state == APP_GAME_FAULT)
        return APP_GAME_ACTION_NONE;
    bool ready = app_game_setup_ready(g);
    if (active(g) && (!ready || !environment->armed))
        return set_state(g, APP_GAME_PAUSED) | APP_GAME_ACTION_STOP;
    if (g->state == APP_GAME_BOOT)
        return set_state(g, APP_GAME_SETUP);
    if (g->state == APP_GAME_SETUP && ready)
        return set_state(g, APP_GAME_DIFFICULTY);
    if ((g->state == APP_GAME_DIFFICULTY || g->state == APP_GAME_READY) && !ready)
        return set_state(g, APP_GAME_SETUP);
    return APP_GAME_ACTION_NONE;
}

static motion_result_t start_allowed(const app_game_t *g) {
    if (!g->environment.configured || !g->environment.drivers_ready)
        return MOTION_NOT_CONFIGURED;
    if (!g->environment.referenced || !g->environment.armed)
        return MOTION_UNHOMED;
    if (!g->environment.host_connected)
        return MOTION_COMM;
    if (g->fault != MOTION_OK)
        return g->fault;
    return g->environment.fault;
}

motion_result_t app_game_event(app_game_t *g, app_game_event_t event, int32_t arg,
                               uint32_t *actions) {
    uint32_t ignored;
    if (!actions)
        actions = &ignored;
    *actions = APP_GAME_ACTION_NONE;
    if (!g || (unsigned)event > APP_GAME_EVENT_RECOVER)
        return MOTION_INVALID;
    if (event != APP_GAME_EVENT_ROTATE && event != APP_GAME_EVENT_SELECT_DIFFICULTY &&
        event != APP_GAME_EVENT_CHILD_FAILED && event != APP_GAME_EVENT_FAULT && arg)
        return MOTION_INVALID;

    if (event == APP_GAME_EVENT_FAULT) {
        *actions = latch_fault(g, fault_reason(arg));
        return MOTION_OK;
    }
    if (event == APP_GAME_EVENT_STOP) {
        *actions = APP_GAME_ACTION_STOP;
        if (active(g))
            *actions |= set_state(g, APP_GAME_PAUSED);
        return MOTION_OK;
    }
    if (event == APP_GAME_EVENT_RECOVER) {
        if (g->state != APP_GAME_FAULT)
            return MOTION_INVALID;
        if (g->environment.armed)
            return MOTION_BUSY;
        if (g->environment.fault != MOTION_OK)
            return fault_reason(g->environment.fault);
        g->fault = MOTION_OK;
        *actions = set_state(g, APP_GAME_SETUP);
        return MOTION_OK;
    }
    if (g->state == APP_GAME_FAULT)
        return g->fault;

    if (event == APP_GAME_EVENT_BUTTON) {
        if (g->state == APP_GAME_DIFFICULTY)
            event = APP_GAME_EVENT_CONFIRM;
        else if (g->state == APP_GAME_READY)
            event = APP_GAME_EVENT_START;
        else if (active(g))
            event = APP_GAME_EVENT_PAUSE;
        else
            return MOTION_INVALID;
    }
    switch (event) {
    case APP_GAME_EVENT_ROTATE:
    case APP_GAME_EVENT_SELECT_DIFFICULTY: {
        if (g->state != APP_GAME_DIFFICULTY && g->state != APP_GAME_READY)
            return active(g) ? MOTION_BUSY : MOTION_INVALID;
        if (event == APP_GAME_EVENT_SELECT_DIFFICULTY && (arg < 1 || arg > 3))
            return MOTION_INVALID;
        int32_t difficulty = arg;
        if (event == APP_GAME_EVENT_ROTATE) {
            /* Reduce first so even INT32_MIN/MAX cannot overflow. */
            difficulty = ((int32_t)g->difficulty - 1 + arg % 3 + 3) % 3 + 1;
            if (!arg)
                return MOTION_OK;
        }
        if (g->difficulty != (uint8_t)difficulty) {
            g->difficulty = (uint8_t)difficulty;
            *actions |= APP_GAME_ACTION_CHANGED | APP_GAME_ACTION_DIFFICULTY;
            *actions |= set_state(g, APP_GAME_DIFFICULTY);
        }
        return MOTION_OK;
    }
    case APP_GAME_EVENT_CONFIRM:
        if (g->state == APP_GAME_READY)
            return MOTION_OK; /* Reconfirmation cannot accidentally start play. */
        if (g->state != APP_GAME_DIFFICULTY)
            return active(g) ? MOTION_BUSY : MOTION_INVALID;
        if (!app_game_setup_ready(g))
            return MOTION_NOT_CONFIGURED;
        *actions = set_state(g, APP_GAME_READY) | APP_GAME_ACTION_DIFFICULTY;
        return MOTION_OK;
    case APP_GAME_EVENT_START:
    case APP_GAME_EVENT_RESUME: {
        app_game_state_t required = event == APP_GAME_EVENT_START ? APP_GAME_READY : APP_GAME_PAUSED;
        if (g->state != required)
            return active(g) ? MOTION_BUSY : MOTION_INVALID;
        motion_result_t result = start_allowed(g);
        if (result != MOTION_OK)
            return result;
        *actions = set_state(g, APP_GAME_PLAYING);
        return MOTION_OK;
    }
    case APP_GAME_EVENT_PAUSE:
        if (g->state == APP_GAME_PAUSED)
            return MOTION_OK;
        if (!active(g))
            return MOTION_INVALID;
        *actions = set_state(g, APP_GAME_PAUSED) | APP_GAME_ACTION_STOP;
        return MOTION_OK;
    case APP_GAME_EVENT_CHILD_STARTED:
        if (g->state == APP_GAME_CHILD_BUSY)
            return MOTION_BUSY;
        if (g->state != APP_GAME_PLAYING)
            return MOTION_INVALID;
        if (!app_game_can_dispatch(g))
            return start_allowed(g);
        *actions = set_state(g, APP_GAME_CHILD_BUSY);
        return MOTION_OK;
    case APP_GAME_EVENT_CHILD_COMPLETE:
        if (g->state != APP_GAME_CHILD_BUSY)
            return MOTION_INVALID;
        *actions = set_state(g, APP_GAME_PLAYING);
        return MOTION_OK;
    case APP_GAME_EVENT_CHILD_FAILED:
        if (g->state != APP_GAME_CHILD_BUSY)
            return MOTION_INVALID;
        *actions = latch_fault(g, fault_reason(arg));
        return MOTION_OK;
    case APP_GAME_EVENT_GAME_OVER:
        if (g->state == APP_GAME_GAME_OVER)
            return MOTION_OK;
        if (g->state == APP_GAME_CHILD_BUSY)
            return MOTION_BUSY; /* Jetson must wait for the current physical move. */
        if (g->state != APP_GAME_PLAYING && g->state != APP_GAME_PAUSED)
            return MOTION_INVALID;
        *actions = set_state(g, APP_GAME_GAME_OVER) | APP_GAME_ACTION_STOP;
        return MOTION_OK;
    case APP_GAME_EVENT_RESET:
        *actions = set_state(g, APP_GAME_SETUP);
        if (g->environment.armed)
            *actions |= APP_GAME_ACTION_STOP;
        return MOTION_OK;
    default:
        return MOTION_INVALID;
    }
}

const char *app_game_state_name(app_game_state_t state) {
    static const char *const names[] = {
        "BOOT", "SETUP", "DIFFICULTY", "READY", "PLAYING", "MOVING", "PAUSED", "GAME OVER", "FAULT"
    };
    return (unsigned)state < sizeof(names) / sizeof(names[0]) ? names[state] : "UNKNOWN";
}
