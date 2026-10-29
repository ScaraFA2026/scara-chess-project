#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "control_types.h"

/* Protocol v2: standard CAN-FD IDs; exactly 64 data bytes, little endian.
 * Joint angles are output radians; Z is absolute millimetres.
 * No request is evidence of physical completion. The adapter owns that test.
 */
#define HP_REQUEST_CAN_ID 0x600U
#define HP_REPLY_CAN_ID 0x601U
#define HP_FRAME_SIZE 64U
#define HP_VERSION 2U
#define HP_HISTORY_SIZE 8U
#define HP_MAX_LEASE_MS 60000U

typedef enum {
    HP_STATUS = 1, HP_OPEN_SESSION = 2, HP_ARM = 3, HP_DISARM = 4,
    HP_STOP = 5, HP_RECOVER = 6, HP_HOME_Z = 7, HP_REFERENCE = 8,
    HP_MOVE_JOINT = 9, HP_MOVE_Z = 10, HP_MOVE_XY = 11,
    HP_PICK_PLACE = 12, HP_MAGNET = 13, HP_DIAG_SELECT = 14,
    HP_DIAG_STAGE = 15, HP_PROBE = 16, HP_PREPARE_Z = 17,
    HP_PREPARE_ROTATION = 18, HP_HOME_ROTATION = 19, HP_MOVE_ROTATION = 20,
    HP_APP_STATUS = 21, HP_GAME_CONTROL = 22, HP_PICK_PLACE_ORIENTED = 23,
    HP_MOVE_LABELS = 24
} hp_opcode_t;

typedef enum {
    HP_GAME_SELECT_DIFFICULTY = 1, HP_GAME_CONFIRM = 2, HP_GAME_START = 3,
    HP_GAME_PAUSE = 4, HP_GAME_RESUME = 5, HP_GAME_END = 6,
    HP_GAME_RESET = 7, HP_GAME_RECOVER = 8
} hp_game_action_t;

typedef enum { HP_ACCEPTED = 1, HP_COMPLETE = 2, HP_REJECTED = 3 } hp_phase_t;
typedef enum {
    HP_DETAIL_NONE = 0, HP_DETAIL_BAD_SESSION = 1, HP_DETAIL_OLD_ID = 2,
    HP_DETAIL_ID_COLLISION = 3, HP_DETAIL_ACTIVE = 4,
    HP_DETAIL_BAD_BOOT_TOKEN = 5, HP_DETAIL_BAD_PAYLOAD = 6,
    HP_DETAIL_ID_EXHAUSTED = 7
} hp_detail_t;

typedef struct {
    hp_opcode_t opcode;
    uint32_t session;
    uint32_t id; /* UINT32_MAX is reserved for the final STOP/DISARM */
    uint32_t boot_token; /* bytes 52..55, zero only for STATUS/APP_STATUS */
    /* OPEN: boot token; ARM: lease ms (new ID can renew an unexpired lease);
     * REFERENCE/MOVE_JOINT: axis 0 or 1;
     * MAGNET: 0/1; DIAG_SELECT: component mask; DIAG_STAGE: 0..3;
     * GAME_CONTROL: action in bits 0..7, argument in bits 8..15, rest zero;
     * MOVE_LABELS: source square bits 0..5, destination bits 6..11, rest zero.
     * Square indexes are display metadata only, with no geometry inference. */
    uint32_t arg;
    /* MOVE_JOINT/Z: [target]; MOVE_XY: [j0,j1];
     * PICK_PLACE: [pick_j0,pick_j1,pick_z,place_j0,place_j1,place_z];
     * MOVE_ROTATION: [degrees]; PICK_PLACE_ORIENTED: PICK_PLACE values followed
     * by pickup and placement degrees. Existing PICK_PLACE remains six floats. */
    float value[8];
} hp_command_t;

typedef struct {
    hp_opcode_t opcode;
    uint32_t session, id;
    hp_phase_t phase;
    motion_result_t result;
    uint16_t flags;
    uint32_t boot_token, active_id, detail;
    float value[6];
} hp_reply_t;

typedef struct {
    bool used;
    uint8_t request[HP_FRAME_SIZE];
    hp_reply_t reply;
} hp_history_t;

typedef struct {
    uint32_t boot_token, session, high_id, active_id;
    uint32_t malformed_count, rejected_count, duplicate_count;
    unsigned next_slot;
    hp_history_t history[HP_HISTORY_SIZE];
} hp_context_t;

/* Dispatch is called only for a new, validated request. Set *pending only for
 * an asynchronous action that has actually started. Return a non-OK result to
 * reject. Fill flags/detail/value as appropriate; protocol identity is retained.
 * OPEN_SESSION must be rejected by the adapter unless idle AND disarmed.
 * The adapter must service its own deadlines and call hp_complete on faults.
 */
typedef motion_result_t (*hp_dispatch_fn)(void *user, const hp_command_t *command,
                                        hp_reply_t *reply, bool *pending);

uint32_t hp_crc32(const uint8_t *data, size_t length);
void hp_init(hp_context_t *ctx, uint32_t boot_token);
motion_result_t hp_decode(const uint8_t *frame, size_t length, hp_command_t *out);
bool hp_encode_command(const hp_command_t *command, uint8_t frame[HP_FRAME_SIZE]);
void hp_encode_reply(const hp_reply_t *reply, uint8_t frame[HP_FRAME_SIZE]);
/* false means malformed framing/CRC: no response and no dispatch. */
bool hp_receive(hp_context_t *ctx, const uint8_t *frame, size_t length,
                hp_dispatch_fn dispatch, void *user, hp_reply_t *reply);
/* Updates the retained action reply. result cannot be BUSY. Copies optional
 * telemetry fields; returns false for an unknown/nonactive/already-final ID. */
bool hp_complete(hp_context_t *ctx, uint32_t id, motion_result_t result,
                 const hp_reply_t *telemetry, hp_reply_t *reply);

#endif
