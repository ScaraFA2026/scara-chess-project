/* Linux-only integration fixture. Production game.c drives the real arm state
 * machine through simulated switches, motor replies and step timer IRQs.
 * The external Jetson bridge sees actual SocketCAN FD frames on a private vcan.
 */
/* motion.c has a private send() helper; keep it distinct from POSIX send(). */
#define send motion_send_to_joint
#include "simulated_arm.h"
#undef send
#include "game.h"
#include "board.h"
#include <errno.h>
#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static int can_socket;
static bool button1;
static KnobGesture gesture;
static void die(const char *what)
{
    perror(what);
    exit(EXIT_FAILURE);
}

static void open_private_bus(void)
{
    const char *iface = "chess_vcan";
    unsigned index = if_nametoindex(iface);
    struct if_nameindex *names = if_nameindex();
    if (!names) die("if_nameindex");
    for (const struct if_nameindex *it=names; it->if_index; ++it) {
        if (strcmp(it->if_name, "lo") && strcmp(it->if_name, iface)) {
            fprintf(stderr,"Run virtual_pcb in an isolated network namespace with only lo and chess_vcan.\n");
            exit(EXIT_FAILURE);
        }
    }
    if_freenameindex(names);
    if (!index) { fprintf(stderr,"Missing interface chess_vcan\n"); exit(EXIT_FAILURE); }
    can_socket=socket(PF_CAN, SOCK_RAW|SOCK_NONBLOCK, CAN_RAW);
    if (can_socket<0) die("CAN socket");
    const int allow_fd=1;
    const canid_t mask=CAN_SFF_MASK|CAN_EFF_FLAG|CAN_RTR_FLAG;
    const struct can_filter filters[]={{GAME_COMMAND,mask},{GAME_EVENT_ACK,mask}};
    const struct sockaddr_can addr={.can_family=AF_CAN,.can_ifindex=(int)index};
    if (setsockopt(can_socket,SOL_CAN_RAW,CAN_RAW_FD_FRAMES,&allow_fd,sizeof allow_fd)<0 ||
        setsockopt(can_socket,SOL_CAN_RAW,CAN_RAW_FILTER,filters,sizeof filters)<0 ||
        bind(can_socket,(const struct sockaddr *)&addr,sizeof addr)<0) die("bind chess_vcan");
}

uint32_t board_now(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC,&t)<0) die("clock_gettime");
    return (uint32_t)((uint64_t)t.tv_sec*1000 + t.tv_nsec/1000000);
}
bool board_receive(unsigned *id, uint8_t *data, unsigned *length)
{
    struct canfd_frame frame;
    ssize_t size=read(can_socket,&frame,sizeof frame);
    if (size<0) {
        if (errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR) return false;
        die("CAN read");
    }
    if (size!=CANFD_MTU || !(frame.flags&CANFD_BRS) || frame.len>CANFD_MAX_DLEN) return false;
    *id=frame.can_id;
    *length=frame.len;
    memcpy(data,frame.data,frame.len);
    return true;
}
bool board_send(unsigned id, const uint8_t *data, unsigned length)
{
    assert(length<=8 && (id==GAME_EVENT || id==GAME_COMMAND_ACK));
    struct canfd_frame frame={.can_id=id,.len=(uint8_t)length,.flags=CANFD_BRS};
    memcpy(frame.data,data,length);
    ssize_t sent=write(can_socket,&frame,sizeof frame);
    if (sent==(ssize_t)sizeof frame) return true;
    if (sent<0 && (errno==EAGAIN || errno==ENOBUFS || errno==EINTR)) return false;
    die("CAN write");
    return false;
}

void board_init(void) {}
void board_tick(void) {}
int board_detents(void) { return 0; }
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
void board_display(Screen screen, const char *info, const char *state, unsigned elo,
                   const uint8_t taken[10], uint16_t move, bool ack_late, const char *queen_pawn_squares)
{
    (void)screen;
    (void)taken;
    printf("DISPLAY %u %u %s|%s%s\n",elo,(unsigned)move,state,info,ack_late?" (event ACK late)":"");
    printf("QUEEN_PAWNS%s\n",queen_pawn_squares);
}
static void grip_changed(bool holding, float j0, float j1)
{
    printf("%s %.8f %.8f\n",holding?"PICK":"PLACE",j0,j1);
}

int main(void)
{
    setvbuf(stdout,NULL,_IOLBF,0);
    open_private_bus();
    reset_hardware(-1);
    observe_grip=grip_changed;
    game_init();
    game_poll();
    puts("READY");
    struct pollfd fd[]={{.fd=can_socket,.events=POLLIN},{.fd=STDIN_FILENO,.events=POLLIN}};
    for (;;) {
        // Advance the physical model rapidly while OLED/event deadlines use board_now().
        unsigned ticks=arm.state==ARM_MOVING ? 200 : 1;
        for (unsigned i=0;i<ticks;++i) {
            advance_hardware_ms();
            game_tick();
            game_poll();
            check_in_flight_pose();
        }
        int n=poll(fd,2,arm.state==ARM_MOVING?1:20);
        if (n<0 && errno==EINTR) continue;
        if (n<0) die("poll");
        if (fd[1].revents&(POLLIN|POLLHUP)) {
            char keys[64];
            ssize_t size=read(STDIN_FILENO,keys,sizeof keys);
            if (size==0) break;
            if (size<0) { if(errno==EINTR) continue; die("stdin"); }
            if (memchr(keys,'b',(size_t)size)) button1=true;
            if (memchr(keys,'k',(size_t)size)) gesture=KNOB_CLICK;
            if (memchr(keys,'n',(size_t)size)) gesture=KNOB_HOLD;
        }
        if ((fd[0].revents|fd[1].revents)&(POLLERR|POLLNVAL)) {
            fprintf(stderr,"Invalid test transport\n");
            return EXIT_FAILURE;
        }
    }
    close(can_socket);
    return EXIT_SUCCESS;
}
