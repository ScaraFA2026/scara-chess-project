#include "host_protocol.h"
#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24,
               "SC protocol requires IEEE-754 binary32 floats");

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static float getfloat(const uint8_t *p) {
    uint32_t bits = get32(p); float v; memcpy(&v, &bits, sizeof v); return v;
}
static void putfloat(uint8_t *p, float v) {
    uint32_t bits; memcpy(&bits, &v, sizeof bits); put32(p, bits);
}
uint32_t hp_crc32(const uint8_t *data, size_t length) {
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
    }
    return ~crc;
}
static bool framing(const uint8_t *f, size_t n) {
    if (!f || n != HP_FRAME_SIZE || f[0] != 'S' || f[1] != 'C' || f[2] != HP_VERSION ||
        (f[3] & 0x80U) || f[12] > 36U || f[13] || f[14] || f[15] ||
        f[60] || f[61] || f[62] || f[63] || get32(f + 56) != hp_crc32(f, 56)) return false;
    for (unsigned i = 16U + f[12]; i < 52; ++i) if (f[i]) return false;
    return true;
}
static unsigned payload_length(hp_opcode_t op) {
    switch (op) {
    case HP_STATUS: case HP_DISARM: case HP_STOP: case HP_RECOVER:
    case HP_HOME_Z: case HP_PROBE: case HP_PREPARE_Z: case HP_PREPARE_ROTATION:
    case HP_HOME_ROTATION: case HP_APP_STATUS: return 0;
    case HP_OPEN_SESSION: case HP_ARM: case HP_REFERENCE: case HP_MOVE_Z:
    case HP_MAGNET: case HP_DIAG_SELECT: case HP_DIAG_STAGE:
    case HP_MOVE_ROTATION: case HP_GAME_CONTROL: case HP_MOVE_LABELS: return 4;
    case HP_MOVE_JOINT: case HP_MOVE_XY: return 8;
    case HP_PICK_PLACE: return 24;
    case HP_PICK_PLACE_ORIENTED: return 32;
    default: return 255;
    }
}
motion_result_t hp_decode(const uint8_t *f, size_t n, hp_command_t *c) {
    if (!c || !framing(f, n)) return MOTION_INVALID;
    memset(c, 0, sizeof *c);
    c->opcode = (hp_opcode_t)f[3]; c->session = get32(f + 4); c->id = get32(f + 8);
    c->boot_token = get32(f + 52);
    unsigned wanted = payload_length(c->opcode);
    if (wanted == 255) return MOTION_UNSUPPORTED;
    bool read_only = c->opcode == HP_STATUS || c->opcode == HP_APP_STATUS;
    if (f[12] != wanted || (read_only ? (c->id != 0 || c->boot_token != 0) : c->id == 0) ||
        (c->id == UINT32_MAX && c->opcode != HP_STOP && c->opcode != HP_DISARM))
        return MOTION_INVALID;
    unsigned count = 0, offset = 16;
    switch (c->opcode) {
    case HP_OPEN_SESSION: case HP_ARM: case HP_REFERENCE: case HP_MAGNET:
    case HP_DIAG_SELECT: case HP_DIAG_STAGE: case HP_MOVE_JOINT:
    case HP_GAME_CONTROL: case HP_MOVE_LABELS:
        c->arg = get32(f + 16); offset = 20; break;
    default: break;
    }
    switch (c->opcode) {
    case HP_MOVE_JOINT: case HP_MOVE_Z: case HP_MOVE_ROTATION: count = 1; break;
    case HP_MOVE_XY: count = 2; break;
    case HP_PICK_PLACE: count = 6; break;
    case HP_PICK_PLACE_ORIENTED: count = 8; break;
    default: break;
    }
    for (unsigned i = 0; i < count; ++i) {
        c->value[i] = getfloat(f + offset + 4 * i);
        if (!isfinite(c->value[i])) return MOTION_INVALID;
    }
    if ((c->opcode == HP_ARM && (!c->arg || c->arg > HP_MAX_LEASE_MS)) ||
        ((c->opcode == HP_REFERENCE || c->opcode == HP_MOVE_JOINT || c->opcode == HP_MAGNET) && c->arg > 1) ||
        (c->opcode == HP_DIAG_STAGE && c->arg > 3) ||
        (c->opcode == HP_MOVE_LABELS && c->arg > 0xfffU)) return MOTION_INVALID;
    if (c->opcode == HP_GAME_CONTROL) {
        unsigned action = c->arg & 0xffU, arg = (c->arg >> 8) & 0xffU;
        if (c->arg > 0xffffU || action < HP_GAME_SELECT_DIFFICULTY || action > HP_GAME_RECOVER ||
            (action == HP_GAME_SELECT_DIFFICULTY ? (arg < 1U || arg > 3U) : arg != 0U))
            return MOTION_INVALID;
    }
    return MOTION_OK;
}
static void header(uint8_t *f, unsigned opcode, uint32_t session, uint32_t id, unsigned n) {
    memset(f, 0, HP_FRAME_SIZE); f[0] = 'S'; f[1] = 'C'; f[2] = HP_VERSION;
    f[3] = (uint8_t)opcode; put32(f + 4, session); put32(f + 8, id); f[12] = (uint8_t)n;
}
bool hp_encode_command(const hp_command_t *c, uint8_t f[HP_FRAME_SIZE]) {
    if (!c || !f || payload_length(c->opcode) == 255) return false;
    header(f, c->opcode, c->session, c->id, payload_length(c->opcode));
    unsigned count = 0, offset = 16;
    switch (c->opcode) {
    case HP_OPEN_SESSION: case HP_ARM: case HP_REFERENCE: case HP_MAGNET:
    case HP_DIAG_SELECT: case HP_DIAG_STAGE: case HP_MOVE_JOINT:
    case HP_GAME_CONTROL: case HP_MOVE_LABELS:
        put32(f + 16, c->arg); offset = 20; break;
    default: break;
    }
    switch (c->opcode) {
    case HP_MOVE_JOINT: case HP_MOVE_Z: case HP_MOVE_ROTATION: count = 1; break;
    case HP_MOVE_XY: count = 2; break;
    case HP_PICK_PLACE: count = 6; break;
    case HP_PICK_PLACE_ORIENTED: count = 8; break;
    default: break;
    }
    for (unsigned i = 0; i < count; ++i) putfloat(f + offset + 4 * i, c->value[i]);
    put32(f + 52, c->boot_token);
    put32(f + 56, hp_crc32(f, 56));
    hp_command_t decoded;
    return hp_decode(f, HP_FRAME_SIZE, &decoded) == MOTION_OK;
}
void hp_encode_reply(const hp_reply_t *r, uint8_t f[HP_FRAME_SIZE]) {
    header(f, (unsigned)r->opcode | 0x80U, r->session, r->id, 40);
    f[16] = (uint8_t)r->phase; f[17] = (uint8_t)r->result;
    f[18] = (uint8_t)r->flags; f[19] = (uint8_t)(r->flags >> 8);
    put32(f + 20, r->boot_token); put32(f + 24, r->active_id); put32(f + 28, r->detail);
    for (unsigned i = 0; i < 6; ++i) putfloat(f + 32 + 4 * i, r->value[i]);
    put32(f + 56, hp_crc32(f, 56));
}
void hp_init(hp_context_t *ctx, uint32_t boot_token) {
    memset(ctx, 0, sizeof *ctx); ctx->boot_token = boot_token;
}
static void base_reply(const hp_context_t *ctx, const hp_command_t *c, hp_reply_t *r) {
    memset(r, 0, sizeof *r); r->opcode = c->opcode; r->session = c->session; r->id = c->id;
    r->boot_token = ctx->boot_token; r->active_id = ctx->active_id;
    r->phase = HP_REJECTED; r->result = MOTION_INVALID;
    for (unsigned i = 0; i < 6; ++i) r->value[i] = NAN;
}
static void reject(hp_context_t *ctx, hp_reply_t *r, motion_result_t result, uint32_t detail) {
    r->phase = HP_REJECTED; r->result = result; r->detail = detail; ++ctx->rejected_count;
}
static void remember(hp_context_t *ctx, const uint8_t *f, const hp_reply_t *r) {
    for (unsigned tried = 0; tried < HP_HISTORY_SIZE; ++tried) {
        unsigned slot = ctx->next_slot;
        ctx->next_slot = (ctx->next_slot + 1U) % HP_HISTORY_SIZE;
        hp_history_t *h = &ctx->history[slot];
        if (h->used && h->reply.id == ctx->active_id) continue;
        h->used = true; memcpy(h->request, f, HP_FRAME_SIZE); h->reply = *r; return;
    }
}
bool hp_receive(hp_context_t *ctx, const uint8_t *f, size_t n,
                hp_dispatch_fn dispatch, void *user, hp_reply_t *r) {
    if (!ctx || !r || !dispatch) return false;
    if (!framing(f, n)) { ++ctx->malformed_count; return false; }
    hp_command_t c;
    motion_result_t decoded = hp_decode(f, n, &c);
    base_reply(ctx, &c, r);
    if (c.opcode == HP_STATUS || c.opcode == HP_APP_STATUS) {
        if (decoded != MOTION_OK) { reject(ctx, r, decoded, HP_DETAIL_BAD_PAYLOAD); return true; }
        bool pending = false;
        r->result = dispatch(user, &c, r, &pending);
        r->phase = r->result == MOTION_OK && !pending ? HP_COMPLETE : HP_REJECTED;
        if (pending) r->result = MOTION_INVALID;
        r->session = ctx->session; r->boot_token = ctx->boot_token; r->active_id = ctx->active_id;
        return true;
    }
    /* Every action is bound to this boot, even if a session number is reused
     * after reset. Reject before duplicate lookup or consuming any new ID. */
    if (!ctx->boot_token || c.boot_token != ctx->boot_token) {
        reject(ctx, r, MOTION_NOT_CONFIGURED, HP_DETAIL_BAD_BOOT_TOKEN); return true;
    }
    /* Compare the entire canonical frame: a CRC collision cannot alter a retry. */
    if (c.session == ctx->session && c.session) {
        for (unsigned i = 0; i < HP_HISTORY_SIZE; ++i) {
            hp_history_t *h = &ctx->history[i];
            if (h->used && h->reply.id == c.id) {
                if (memcmp(h->request, f, HP_FRAME_SIZE) != 0)
                    reject(ctx, r, MOTION_INVALID, HP_DETAIL_ID_COLLISION);
                else { *r = h->reply; ++ctx->duplicate_count; }
                return true;
            }
        }
    }
    if (c.opcode == HP_OPEN_SESSION) {
        if (!ctx->boot_token || c.arg != ctx->boot_token) {
            reject(ctx, r, MOTION_NOT_CONFIGURED, HP_DETAIL_BAD_BOOT_TOKEN); return true;
        }
        if (!c.session || c.session <= ctx->session || c.id != 1U) {
            reject(ctx, r, MOTION_INVALID, HP_DETAIL_BAD_SESSION); return true;
        }
    } else if (!c.session || c.session != ctx->session) {
        reject(ctx, r, MOTION_INVALID, HP_DETAIL_BAD_SESSION); return true;
    } else if (!c.id || c.id <= ctx->high_id) {
        reject(ctx, r, MOTION_INVALID, HP_DETAIL_OLD_ID); return true;
    }
    /* Preserve one final interrupt ID. Invalid requests cannot consume it and
     * strand an active action without a new STOP/DISARM identity. */
    if (c.id == UINT32_MAX &&
        (decoded != MOTION_OK || (c.opcode != HP_STOP && c.opcode != HP_DISARM))) {
        reject(ctx, r, MOTION_INVALID, HP_DETAIL_ID_EXHAUSTED); return true;
    }
    if (decoded != MOTION_OK) {
        reject(ctx, r, decoded, HP_DETAIL_BAD_PAYLOAD);
        if (c.opcode != HP_OPEN_SESSION) { ctx->high_id = c.id; remember(ctx, f, r); }
        return true;
    }
    bool game_pause = c.opcode == HP_GAME_CONTROL && c.arg == HP_GAME_PAUSE;
    if (ctx->active_id && c.opcode != HP_STOP && c.opcode != HP_DISARM && c.opcode != HP_ARM && !game_pause) {
        reject(ctx, r, MOTION_BUSY, HP_DETAIL_ACTIVE);
        if (c.opcode != HP_OPEN_SESSION) { ctx->high_id = c.id; remember(ctx, f, r); }
        return true;
    }
    bool pending = false;
    motion_result_t result = dispatch(user, &c, r, &pending);
    if (c.opcode == HP_OPEN_SESSION && pending) result = MOTION_INVALID;
    if (result == MOTION_OK && c.opcode == HP_OPEN_SESSION) {
        memset(ctx->history, 0, sizeof ctx->history); ctx->next_slot = 0;
        ctx->session = c.session; ctx->high_id = 0;
    }
    if (result == MOTION_OK) {
        r->phase = pending ? HP_ACCEPTED : HP_COMPLETE; r->result = MOTION_OK;
        if (pending) ctx->active_id = c.id;
    } else reject(ctx, r, result, r->detail);
    r->opcode = c.opcode; r->session = c.session; r->id = c.id;
    r->boot_token = ctx->boot_token; r->active_id = ctx->active_id;
    if (c.session == ctx->session) { ctx->high_id = c.id; remember(ctx, f, r); }
    return true;
}
bool hp_complete(hp_context_t *ctx, uint32_t id, motion_result_t result,
                 const hp_reply_t *telemetry, hp_reply_t *reply) {
    if (!ctx || !id || id != ctx->active_id || result == MOTION_BUSY) return false;
    for (unsigned i = 0; i < HP_HISTORY_SIZE; ++i) {
        hp_history_t *h = &ctx->history[i];
        if (!h->used || h->reply.id != id || h->reply.phase != HP_ACCEPTED) continue;
        if (telemetry) {
            h->reply.flags = telemetry->flags; h->reply.detail = telemetry->detail;
            memcpy(h->reply.value, telemetry->value, sizeof h->reply.value);
        }
        ctx->active_id = 0; h->reply.active_id = 0;
        h->reply.phase = HP_COMPLETE; h->reply.result = result;
        if (reply) *reply = h->reply;
        return true;
    }
    return false;
}
