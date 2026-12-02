/* Exercise the firmware game loop at its CAN, UI and arm boundaries. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../Game/game.c"

typedef struct { uint8_t data[64]; unsigned id, length; } Frame;
static Frame incoming, command_ack, event;
static bool tx_blocked;
static bool button1;
static KnobGesture gesture;
static int detents;
static uint32_t now;
static unsigned starts, arm_polls;
static ArmState motor;
static ArmTransfer accepted[2];
static const char *shown_info, *shown_state;
static char shown_queens[25];
static unsigned shown_elo;
static bool shown_late;
void board_init(void) {}
void board_tick(void) {}
uint32_t board_now(void) { return now; }
bool board_turn_pressed(bool enabled)
{
    bool pressed = button1 && enabled;
    button1 = false;
    return pressed;
}
KnobGesture board_knob_gesture(Screen screen, bool enabled)
{
    (void)screen;
    KnobGesture result = enabled ? gesture : KNOB_NONE;
    gesture = KNOB_NONE;
    return result;
}
int board_detents(void) { int n=detents; detents=0; return n; }
bool board_receive(unsigned *id, uint8_t *p, unsigned *len)
{
    if (!incoming.length) return false;
    *id=incoming.id; *len=incoming.length; memcpy(p,incoming.data,*len);
    incoming.length=0; return true;
}
bool board_send(unsigned id, const uint8_t *p, unsigned len)
{
    if (tx_blocked) return false;
    Frame *f = id==GAME_EVENT ? &event : &command_ack;
    assert(len<=8);
    f->id=id; f->length=len; memcpy(f->data,p,len); return true;
}
void board_display(Screen screen, const char *info, const char *state, unsigned elo,
                   const uint8_t taken[10], uint16_t move, bool late, const char *queen_pawn_squares)
{
    (void)screen;
    (void)taken; (void)move;
    snprintf(shown_queens,sizeof shown_queens,"%s",queen_pawn_squares);
    shown_info=info; shown_state=state; shown_elo=elo; shown_late=late;
}
bool arm_can_init(void) { return true; }
ArmState arm_init(void) { return motor; }
void arm_abort(void) { motor=ARM_INTERRUPTED; }
void arm_probe(void) { motor=ARM_IDLE; }
bool arm_start(const ArmTransfer *t, unsigned n)
{
    assert(n<=2 && n>0 && motor!=ARM_MOVING);
    memcpy(accepted,t,n*sizeof *t); ++starts; motor=ARM_MOVING; return true;
}
ArmState arm_poll(void) { ++arm_polls; return motor; }
void arm_tick(void) {}
static Frame cmd(unsigned op, unsigned seq, unsigned len)
{
    Frame f={.id=GAME_COMMAND,.length=len,.data={GAME_VERSION,(uint8_t)op}};
    write_u16(f.data+2,seq);
    return f;
}
static void submit(Frame f, unsigned status)
{
    incoming=f;
    command_ack.length=0;
    game_poll();
    assert(command_ack.id==GAME_COMMAND_ACK && command_ack.length==5);
    assert(!memcmp(command_ack.data,f.data,4) && command_ack.data[4]==status);
}
static void ack_event(void)
{
    incoming=event; incoming.id=GAME_EVENT_ACK; incoming.length=5; incoming.data[4]=ACK_OK;
    game_poll();
}
static void knob_click(void) { gesture=KNOB_CLICK; game_poll(); }
static void button(void) { button1=true; game_poll(); }
static void reset(ArmState state)
{
    memset(&game,0,sizeof game);
    memset(&event,0,sizeof event);
    motor=state; now=starts=arm_polls=0; tx_blocked=false; game_init(); game_poll();
}
int main(void)
{
    reset(ARM_IDLE);
    assert(strstr(shown_info,"not connected"));
    button(); assert(!event.length);
    gesture=KNOB_HOLD; game_poll(); assert(!event.length);
    submit(cmd(CMD_USER_TURN,5,4),ACK_FAULT);
    submit(cmd(CMD_CONNECT,65533,4),ACK_OK);
    submit(cmd(CMD_BOARD_LOCKED,65534,4),ACK_OK);
    submit(cmd(CMD_CONNECT,65533,4),ACK_OK);
    assert(game.screen==SETUP);
    detents=30; game_poll(); assert(shown_elo==2850);
    detents=-100; game_poll(); assert(shown_elo==1350);
    detents=4; game_poll(); assert(shown_elo==1550);
    button(); assert(game.screen==SETUP && !game.pending);
    knob_click(); assert(event.data[1]==EVT_SETUP && event.length==6 && read_u16(event.data+4)==1550);
    uint16_t setup_seq=read_u16(event.data+2);
    now=1999; game_poll(); assert(!game.late);
    now=2000; game_poll(); assert(shown_late && read_u16(event.data+2)==setup_seq);
    ack_event();
    submit(cmd(CMD_BAD_SETUP,65535,4),ACK_OK); assert(strstr(shown_info,"improper"));
    knob_click(); assert(game.screen==SETUP_RETRY && !game.pending);
    button(); assert(game.screen==CHECK_SETUP && game.pending && event.data[1]==EVT_SETUP && read_u16(event.data+4)==1550);
    ack_event();
    submit(cmd(CMD_USER_TURN,0,4),ACK_OK);
    knob_click(); assert(game.screen==WHITE && !game.pending);
    button(); ack_event();
    submit(cmd(CMD_ILLEGAL,1,4),ACK_OK); assert(strstr(shown_info,"Illegal"));
    button();
    assert(event.data[1]==EVT_END_TURN && event.length==4);
    Frame m=cmd(CMD_MOVE,2,64);
    const float values[14]={.04f,.12f,117.5f,.15f,.09f,117.5f,28.8f,
                            .06f,.04f,99,.08f,.16f,120,50.4f};
    memcpy(m.data+4,values,sizeof values);
    tx_blocked=true;
    incoming=m; unsigned polled=arm_polls; game_poll(); assert(arm_polls==polled);
    tx_blocked=false; game_poll(); assert(arm_polls>polled && starts==1);
    assert(accepted[1].pick.depth==99 && accepted[1].place.depth==120 && accepted[1].rotation==50.4f);
    submit(m,ACK_OK); assert(starts==1);
    gesture=KNOB_HOLD; game_poll(); assert(game.screen==ROBOT && game.moving);
    Frame altered=m; altered.data[4]^=1; submit(altered,ACK_INVALID);
    submit(cmd(CMD_CONNECT,100,4),ACK_BUSY); assert(game.screen==ROBOT);
    now+=240000; game_poll(); assert(game.moving);
    motor=ARM_COMPLETE; game_poll(); /* DONE queues behind the lost END_TURN ACK. */
    assert(event.data[1]==EVT_END_TURN); ack_event();
    assert(event.data[1]==EVT_DONE && event.length==6 && read_u16(event.data+4)==2);
    ack_event(); assert(!game.pending);
    Frame extra=cmd(CMD_MOVE,3,32); memcpy(extra.data+4,values,28); submit(extra,ACK_OK);
    assert(starts==2);
    motor=ARM_COMPLETE; game_poll(); ack_event();
    Frame mismatch=cmd(CMD_FAULT,4,5); mismatch.data[4]=ERR_POSITION;
    for (unsigned attempt=0; attempt<2; ++attempt) {
        write_u16(mismatch.data+2,4+attempt);
        submit(mismatch,ACK_OK); assert(game.screen==POSITION_MISMATCH && strstr(shown_info,"Button 1"));
        knob_click(); assert(game.screen==POSITION_MISMATCH && !game.pending);
        button(); assert(game.screen==RECHECK_POSITION && game.pending && event.data[1]==EVT_END_TURN);
        ack_event(); button(); assert(!game.pending && starts==2);
    }
    Frame metrics=cmd(CMD_METRICS,6,16); metrics.data[4]=1; metrics.data[10]=2;
    write_u16(metrics.data+14,25); submit(metrics,ACK_OK); assert(game.taken[6]==2 && game.move==25);
    submit(cmd(CMD_USER_TURN,7,4),ACK_OK); assert(strstr(shown_state,"White to move"));
    Frame end=cmd(CMD_GAME_OVER,8,5); end.data[4]=3; submit(end,ACK_OK); assert(!strcmp(shown_state,"Draw"));
    button(); assert(!game.pending);
    gesture=KNOB_HOLD; game_poll(); assert(game.screen==NEW_GAME_WAIT && event.data[1]==EVT_NEW_GAME);
    ack_event(); submit(cmd(CMD_NEW_GAME,9,4),ACK_OK);
    assert(game.screen==SETUP && game.move==1 && game.taken[6]==0 && game.board_locked);
    reset(ARM_Z_FAULT);
    submit(cmd(CMD_CONNECT,11,4),ACK_OK);
    assert(event.data[1]==EVT_FAULT && event.data[4]==ERR_Z && strstr(shown_info,"Z-axis"));
    ack_event();
    for (unsigned interrupted=0; interrupted<2; ++interrupted) {
        reset(ARM_IDLE);
        submit(cmd(CMD_CONNECT,10,4),ACK_OK); submit(cmd(CMD_BOARD_LOCKED,11,4),ACK_OK);
        knob_click(); ack_event(); submit(cmd(CMD_USER_TURN,12,4),ACK_OK); button(); ack_event();
        m=cmd(CMD_MOVE,13,64); memcpy(m.data+4,values,sizeof values); submit(m,ACK_OK);
        if (interrupted) {
            Frame fault=cmd(CMD_FAULT,14,5); fault.data[4]=ERR_POSITION;
            submit(fault,ACK_OK); submit(fault,ACK_OK);
            assert(motor==ARM_INTERRUPTED && !game.moving && !game.pending && strstr(shown_info,"mismatch"));
        } else {
            motor=ARM_DRIVE_FAULT; game_poll();
            assert(event.data[1]==EVT_FAULT && event.data[4]==ERR_QDD && !game.moving);
            now+=2001; game_poll(); assert(shown_late && strstr(shown_info,"controller fault"));
            ack_event();
        }
        submit(cmd(CMD_CONNECT,100,4),ACK_OK);
        assert(event.data[1]==EVT_FAULT && event.data[4]==(interrupted?ERR_POSITION:ERR_QDD));
        assert(strstr(shown_info,interrupted?"mismatch":"controller fault"));
        ack_event(); button(); assert(!game.pending);
        gesture=KNOB_HOLD; game_poll(); assert(game.screen==FAILED && !game.pending);
    }
    reset(ARM_IDLE);
    submit(cmd(CMD_CONNECT,1,4),ACK_OK);
    Frame marked=cmd(CMD_METRICS,2,24);
    write_u16(marked.data+14,19);
    marked.data[16]=0x81; marked.data[18]=0x02;
    submit(marked,ACK_OK); assert(!strcmp(shown_queens," a1 h1 b3"));
    marked.data[16]=0xff; marked.data[18]=0;
    write_u16(marked.data+2,3);
    submit(marked,ACK_OK); assert(!strcmp(shown_queens," a1 b1 c1 d1 e1 f1 g1 h1"));
    marked.data[23]=0x80;
    write_u16(marked.data+2,4); write_u16(marked.data+14,20);
    submit(marked,ACK_INVALID);
    assert(game.move==19 && !strcmp(shown_queens," a1 b1 c1 d1 e1 f1 g1 h1"));
    write_u16(metrics.data+2,5);
    submit(metrics,ACK_OK); assert(!shown_queens[0]);
    marked.data[16]=0; write_u16(marked.data+2,6);
    submit(marked,ACK_OK); assert(!strcmp(shown_queens," h8"));
    submit(cmd(CMD_CONNECT,7,4),ACK_OK); assert(!shown_queens[0]);
    puts("PASS CAN-FD DLC, both ACK directions, retry and sequence wrap, Elo, button gating, OLED states and queen squares, queued DONE, multi-batch moves");
}
