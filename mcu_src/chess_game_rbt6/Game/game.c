#include "game.h"
#include "board.h"
#include "motion.h"
#include "protocol.h"
#include <string.h>

static const char *const errors[] = {
    "", "QDD100 not detected", "PCB no ACK (command)", "Jetson not connected",
    "Z-axis stepper fault", "Wrist stepper fault", "Vision error",
    "Stockfish error", "Calibration missing", "Game protocol fault", "Board position mismatch"
};
static const char *const titles[] = {"Waiting for Jetson", "Locating board", "Set Elo and pieces. Press knob",
    "Checking board setup", "White to move. Press Button 1 when done", "Checking white move",
    "Robot to move", "Game over", "Game stopped", "Board position mismatch", "Checking board position", "New game",
    "Set Elo and pieces. Button 1 to retry"};
static struct {
    Screen screen;
    const char *info, *outcome, *latched_info;
    unsigned elo;
    uint8_t taken[10], arm_fault;
    char queen_pawn_squares[8 * 3 + 1];
    uint16_t move, tx_seq, active_move, connect_seq;
    bool connected, dirty, moving, probing, pending, late, can_ready, move_armed, board_locked;
    uint8_t ack_retry[5], queued_op, queued_len;
    uint16_t queued_value;
    bool retrying_ack;
    uint8_t event[8], event_len;
    uint32_t sent_at;
    uint8_t last[64], last_len, last_ack;
    uint16_t last_seq;
} game;

static void display(Screen screen, const char *info)
{
    game.screen = screen;
    game.info = info;
    game.dirty = true;
}
static unsigned arm_error(ArmState state)
{
    switch (state) {
    case ARM_DRIVE_FAULT: case ARM_QDD_FAULT: return ERR_QDD;
    case ARM_Z_FAULT: return ERR_Z;
    case ARM_TOOL_FAULT: return ERR_WRIST;
    default: return ERR_NONE;
    }
}
static void latch_fault(uint8_t code, const char *info)
{
    game.arm_fault = code;
    game.latched_info = info;
    display(FAILED, info);
}
static void send_event(uint8_t opcode, unsigned length, uint16_t value)
{
    if (game.pending) {
        /* A previous event ACK may have been lost while its consequence was already executed. */
        game.queued_op = opcode;
        game.queued_len = length;
        game.queued_value = value;
        return;
    }
    game.event[0] = GAME_VERSION;
    game.event[1] = opcode;
    write_u16(game.event+2, ++game.tx_seq);
    write_u16(game.event+4, value);
    game.event_len = (uint8_t)length;
    game.pending = true;
    game.late = false;
    game.sent_at = board_now();
    (void)board_send(GAME_EVENT, game.event, length);
}
static void ack(const uint8_t *command, uint8_t status)
{
    uint8_t response[5];
    memcpy(response, command, 4);
    response[4] = status;
    if (!board_send(GAME_COMMAND_ACK, response, sizeof response)) {
        memcpy(game.ack_retry,response,sizeof response);
        game.retrying_ack = true;
    } else if (response[1]==CMD_MOVE && status==ACK_OK) {
        game.move_armed = true;
    }
}
static bool newer(uint16_t value, uint16_t before)
{
    uint16_t diff = (uint16_t)(value - before);
    return diff != 0 && diff < 0x8000;
}
static float wire_float(const uint8_t *data)
{
    float value;
    _Static_assert(sizeof value == 4, "CAN commands require IEEE float32");
    memcpy(&value,data,4); /* STM32G4 is little endian. */
    return value;
}
static ArmPose decode_pose(const uint8_t *p)
{
    return (ArmPose){wire_float(p),wire_float(p+4),wire_float(p+8)};
}
static uint8_t command(const uint8_t *p, unsigned len)
{
    uint16_t seq = read_u16(p+2);
    if (game.screen==NEW_GAME_WAIT && p[1]!=CMD_NEW_GAME && p[1]!=CMD_CONNECT) return ACK_BUSY;
    switch (p[1]) {
    case CMD_CONNECT:
        if (len != 4) return ACK_INVALID;
        if (game.moving) return ACK_BUSY;
        game.connected = true;
        game.board_locked = false;
        game.connect_seq = seq;
        game.pending = game.late = false;
        game.queued_op = 0;
        /* Include the new session sequence in event numbering to avoid stale event ACKs. */
        game.tx_seq = seq;
        game.move = 1;
        memset(game.taken,0,sizeof game.taken);
        game.queen_pawn_squares[0]='\0';
        if (game.arm_fault) display(FAILED,game.latched_info);
        else {
            display(LOCKING,"Jetson connected");
            game.probing = true;
            arm_probe();
        }
        return ACK_OK;
    case CMD_METRICS: {
        if ((len != 16 && len != 24) || !read_u16(p+14)) return ACK_INVALID;
        char squares[sizeof game.queen_pawn_squares] = {0};
        unsigned used=0;
        for (unsigned rank=0; len==24 && rank<8; ++rank) {
            for (unsigned file=0; file<8; ++file) {
                if (!(p[16+rank] & (1U << file))) continue;
                if (used+3 >= sizeof squares) return ACK_INVALID;
                squares[used++]=' ';
                squares[used++]=(char)('a'+file);
                squares[used++]=(char)('1'+rank);
            }
        }
        memcpy(game.queen_pawn_squares,squares,sizeof squares);
        memcpy(game.taken,p+4,10);
        game.move = read_u16(p+14);
        game.dirty = true;
        return ACK_OK;
    }
    case CMD_FAULT:
        if (len != 5 || !p[4] || p[4] >= sizeof errors/sizeof errors[0]) return ACK_INVALID;
        if (game.moving) {
            arm_abort();
            game.moving = game.move_armed = false;
            latch_fault(p[4],errors[p[4]]);
        } else if (!game.arm_fault) {
            if (p[4]==ERR_POSITION && (game.screen==ROBOT || game.screen==RECHECK_POSITION))
                display(POSITION_MISMATCH,"Check board. Press Button 1 to retry.");
            else display(FAILED,errors[p[4]]);
        }
        return ACK_OK;
    case CMD_BOARD_LOCKED:
        if (len != 4) return ACK_INVALID;
        if (game.screen != LOCKING) return ACK_BUSY;
        game.board_locked = true;
        display(SETUP,"Board detected. Place the pieces.");
        return ACK_OK;
    case CMD_NEW_GAME:
        if (len != 4) return ACK_INVALID;
        if (game.arm_fault) return ACK_FAULT;
        if (game.screen!=NEW_GAME_WAIT || !game.board_locked || game.moving) return ACK_BUSY;
        game.move = 1;
        memset(game.taken,0,sizeof game.taken);
        game.queen_pawn_squares[0]='\0';
        display(SETUP,"New game. Set up pieces and trays.");
        return ACK_OK;
    case CMD_BAD_SETUP:
        if (len != 4) return ACK_INVALID;
        if (game.screen != CHECK_SETUP) return ACK_BUSY;
        display(SETUP_RETRY,"Board configuration improper.");
        return ACK_OK;
    case CMD_ILLEGAL:
        if (len != 4) return ACK_INVALID;
        if (game.screen != CHECK_WHITE) return ACK_BUSY;
        display(WHITE,"Illegal move. Fix board, press Button 1.");
        return ACK_OK;
    case CMD_USER_TURN:
        if (len != 4) return ACK_INVALID;
        if (game.screen != CHECK_SETUP && game.screen != ROBOT && game.screen != CHECK_WHITE &&
            game.screen != RECHECK_POSITION) return ACK_BUSY;
        if (game.moving) return ACK_BUSY;
        display(WHITE,"Board ready. Press Button 1 after moving.");
        return ACK_OK;
    case CMD_GAME_OVER:
        if (len != 5 || p[4] < 1 || p[4] > 3) return ACK_INVALID;
        if (game.arm_fault) return ACK_FAULT;
        if (game.moving) return ACK_BUSY;
        game.outcome = p[4]==1 ? "White wins" : p[4]==2 ? "Black wins" : "Draw";
        display(FINISHED,"Game complete");
        return ACK_OK;
    case CMD_MOVE: {
        if (len != 32 && len != 64) return ACK_INVALID;
        unsigned count = len==32 ? 1U : 2U;
        if (count==2 && (p[60] || p[61] || p[62] || p[63])) return ACK_INVALID;
        if (game.arm_fault) return ACK_FAULT;
        if (game.probing) return ACK_BUSY;
        if ((game.screen != CHECK_WHITE && game.screen != ROBOT) || game.moving) return ACK_BUSY;
        ArmTransfer transfer[2];
        for (unsigned i=0; i<count; ++i) {
            const uint8_t *base = p+4+28*i;
            transfer[i] = (ArmTransfer){.pick=decode_pose(base), .place=decode_pose(base+12),
                                       .rotation=wire_float(base+24)};
        }
        if (!arm_start(transfer,count)) return ACK_INVALID;
        game.move_armed = false;
        game.active_move = seq;
        game.moving = true;
        display(ROBOT,"Move accepted");
        return ACK_OK;
    }
    default: return ACK_INVALID;
    }
}
static void receive_command(const uint8_t *p, unsigned len)
{
    if (len < 4) return;
    if (p[0] != GAME_VERSION) { ack(p,ACK_INVALID); return; }
    uint16_t seq = read_u16(p+2);
    if (game.last_len && seq == game.last_seq && p[1]==game.last[1]) {
        ack(p,(len == game.last_len && memcmp(p,game.last,len)==0) ? game.last_ack : ACK_INVALID);
        return;
    }
    if (p[1] == CMD_CONNECT && len == 4 && game.connected && seq == game.connect_seq) {
        ack(p,ACK_OK);
        return;
    }
    if (p[1] != CMD_CONNECT && (!game.connected || !game.last_len || !newer(seq,game.last_seq))) {
        ack(p,game.connected ? ACK_INVALID : ACK_FAULT);
        return;
    }
    uint8_t status = command(p,len);
    ack(p,status);
    if (p[1] == CMD_CONNECT && status != ACK_OK) return;
    memcpy(game.last,p,len);
    game.last_len = (uint8_t)len;
    game.last_seq = seq;
    game.last_ack = status;
    if (p[1] == CMD_CONNECT && status == ACK_OK && game.arm_fault) send_event(EVT_FAULT,5,game.arm_fault);
}
static void receive_ack(const uint8_t *p, unsigned len)
{
    if (len != 5 || !game.pending || memcmp(p,game.event,4) != 0) return;
    game.pending = game.late = false;
    game.dirty = true;
    if (p[4] != ACK_OK) {
        game.queued_op = 0;
        if (game.moving) {
            arm_abort();
            game.moving = game.move_armed = false;
            latch_fault(ERR_PROTOCOL,errors[ERR_PROTOCOL]);
        } else if (!game.arm_fault) display(FAILED,errors[ERR_PROTOCOL]);
    } else if (game.queued_op) {
        uint8_t op = game.queued_op;
        game.queued_op = 0;
        send_event(op,game.queued_len,game.queued_value);
    }
}
void game_init(void)
{
    board_init();
    game.elo = 1500;
    game.move = 1;
    game.can_ready = arm_can_init();
    game.arm_fault = game.can_ready ? arm_error(arm_init()) : ERR_PROTOCOL;
    if (game.arm_fault) {
        const char *warning = errors[game.arm_fault];
        if (game.arm_fault == ERR_Z) warning = "Z-axis stepper not detected";
        if (game.arm_fault == ERR_WRIST) warning = "Wrist stepper not detected";
        latch_fault(game.arm_fault, warning);
    }
    else display(OFFLINE,errors[ERR_JETSON]);
}
void game_tick(void)
{
    board_tick();
    arm_tick();
}
void game_poll(void)
{
    uint8_t bytes[64];
    unsigned id,len;
    if (game.retrying_ack && board_send(GAME_COMMAND_ACK, game.ack_retry, sizeof game.ack_retry)) {
        game.retrying_ack = false;
        if (game.ack_retry[1]==CMD_MOVE && game.ack_retry[4]==ACK_OK) game.move_armed = true;
    }
    for (unsigned n=0; game.can_ready && !game.retrying_ack && n<3 && board_receive(&id,bytes,&len); ++n) {
        if (id==GAME_COMMAND) receive_command(bytes,len);
        if (id==GAME_EVENT_ACK) receive_ack(bytes,len);
    }
    if (game.probing) {
        ArmState state = arm_poll();
        game.probing = state == ARM_MOVING;
        unsigned code = arm_error(state);
        if (code) {
            latch_fault(code,state==ARM_DRIVE_FAULT ? "QDD100 controller fault" : errors[code]);
            send_event(EVT_FAULT,5,code);
        }
    }
    if (game.moving && game.move_armed) {
        ArmState state = arm_poll();
        unsigned code = arm_error(state);
        if (code || state==ARM_COMPLETE) {
            game.moving = false;
            if (code) {
                latch_fault(code,state==ARM_DRIVE_FAULT ? "QDD100 controller fault" : errors[code]);
                send_event(EVT_FAULT,5,code);
            } else {
                send_event(EVT_DONE,6,game.active_move);
            }
        }
    }
    if (game.pending && board_now()-game.sent_at >= 2000U) {
        if (!game.late) { game.late = true; game.dirty = true; }
        game.sent_at = board_now();
        (void)board_send(GAME_EVENT,game.event,game.event_len);
    }
    int change = board_detents();
    if ((game.screen==SETUP || game.screen==SETUP_RETRY) && change) {
        int next = (int)game.elo + change*50;
        game.elo = (unsigned)(next<1350 ? 1350 : next>2850 ? 2850 : next);
        game.dirty = true;
    }
    bool controls_enabled = game.board_locked && !game.arm_fault && !game.moving &&
                       !game.probing && game.screen!=NEW_GAME_WAIT;
    KnobGesture knob = board_knob_gesture(game.screen, controls_enabled);
    bool turn_enabled = controls_enabled && !game.pending &&
                        (game.screen==WHITE || game.screen==POSITION_MISMATCH || game.screen==SETUP_RETRY);
    bool turn_pressed = board_turn_pressed(turn_enabled);
    bool confirm_setup = knob == KNOB_CLICK && game.screen==SETUP && controls_enabled && !game.pending;
    if (knob == KNOB_HOLD && controls_enabled) {
        display(NEW_GAME_WAIT,"Waiting for Jetson");
        send_event(EVT_NEW_GAME,4,0);
    } else if (confirm_setup || (turn_pressed && game.screen==SETUP_RETRY)) {
        send_event(EVT_SETUP,6,(uint16_t)game.elo);
        display(CHECK_SETUP,"Checking initial position");
    } else if (turn_pressed && turn_enabled) {
        send_event(EVT_END_TURN,4,0);
        if (game.screen==WHITE) display(CHECK_WHITE,"Waiting for Jetson");
        else display(RECHECK_POSITION,"Checking board position");
    }
    if (game.dirty) {
        board_display(game.screen, game.info,
                      game.screen==FINISHED ? game.outcome : titles[game.screen],
                      game.elo,game.taken,game.move,game.late,game.queen_pawn_squares);
        game.dirty = false;
    }
}
