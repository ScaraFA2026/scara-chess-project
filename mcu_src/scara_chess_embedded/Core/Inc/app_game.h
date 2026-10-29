#ifndef APP_GAME_H
#define APP_GAME_H

#include "control_types.h"

/* Pure application lifecycle. This module has no hardware callbacks, timers,
 * motor targets, chess rules, or authority to arm an actuator. The runtime owns
 * driver setup/reference and the ARM lease; Jetson owns chess and difficulty.
 */
typedef enum {
    APP_GAME_BOOT = 0,
    APP_GAME_SETUP,
    APP_GAME_DIFFICULTY,
    APP_GAME_READY,
    APP_GAME_PLAYING,
    APP_GAME_CHILD_BUSY,
    APP_GAME_PAUSED,
    APP_GAME_GAME_OVER,
    APP_GAME_FAULT
} app_game_state_t;

typedef struct {
    bool configured;
    bool drivers_ready;
    bool referenced;
    bool host_connected;
    bool armed; /* Current external ARM lease, never a setup readiness bit. */
    motion_result_t fault;
} app_game_environment_t;

typedef enum {
    APP_GAME_EVENT_ROTATE = 0,       /* arg: signed detent delta. */
    APP_GAME_EVENT_SELECT_DIFFICULTY, /* arg: 1..3, software choice for Jetson. */
    APP_GAME_EVENT_CONFIRM,
    APP_GAME_EVENT_BUTTON,          /* DIFFICULTY: confirm; READY: start; active: pause. */
    APP_GAME_EVENT_START,
    APP_GAME_EVENT_PAUSE,
    APP_GAME_EVENT_RESUME,          /* Explicit host/operator reconciliation after pause. */
    APP_GAME_EVENT_GAME_OVER,       /* Jetson reports the game result. */
    APP_GAME_EVENT_RESET,
    APP_GAME_EVENT_CHILD_STARTED,   /* Only after sequence_start actually succeeds. */
    APP_GAME_EVENT_CHILD_COMPLETE,  /* Only after the child reports physical completion. */
    APP_GAME_EVENT_CHILD_FAILED,    /* arg: motion_result_t. */
    APP_GAME_EVENT_STOP,
    APP_GAME_EVENT_FAULT,           /* arg: motion_result_t. */
    APP_GAME_EVENT_RECOVER          /* Only after external recovery succeeds, disarmed. */
} app_game_event_t;

enum {
    APP_GAME_ACTION_NONE = 0,
    APP_GAME_ACTION_CHANGED = 1U << 0,
    APP_GAME_ACTION_STOP = 1U << 1,
    APP_GAME_ACTION_DIFFICULTY = 1U << 2
};

typedef struct {
    app_game_state_t state;
    uint8_t difficulty; /* 1..3. No implied engine strength or physical parameters. */
    motion_result_t fault;
    app_game_environment_t environment;
} app_game_t;

void app_game_init(app_game_t *);
bool app_game_setup_ready(const app_game_t *);
bool app_game_can_dispatch(const app_game_t *);
/* Supply current facts before dispatch. A readiness/ARM loss during play pauses
 * and emits STOP; restoration never resumes. A fault latches until RECOVER.
 * Apply STOP immediately through the existing safe-stop runtime path. STOP is
 * an intent, not evidence of a physically confirmed stop, and never releases a
 * magnet or restarts the interrupted child. */
uint32_t app_game_update(app_game_t *, const app_game_environment_t *);
/* All events are bounded and consume no queues. Except ROTATE, SELECT_DIFFICULTY,
 * CHILD_FAILED and FAULT, arg must be zero. Runtime debounce produces one BUTTON
 * event per press; protocol identities provide transport retry deduplication.
 * Call can_dispatch immediately before starting the existing pick/place child,
 * then CHILD_STARTED on success. The runtime must discard stale child events
 * after stop/reset; this module does not own command IDs. */
motion_result_t app_game_event(app_game_t *, app_game_event_t, int32_t arg,
                               uint32_t *actions);
const char *app_game_state_name(app_game_state_t);

#endif
