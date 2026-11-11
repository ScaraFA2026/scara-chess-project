#include "hal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../../Core/Src/qdd_joint.c"

static FDCAN_HandleTypeDef can;
static GPIO_TypeDef pins[2] = {{0,0},{1,0}};
static moteus_motor_t motors[2];
static QDDJoint_t *joints[2];
static uint32_t now;
static float physical[2], offset[2], direction[2];
static int override_switch[2];
static bool drop[2], ignore_zero, reject_tx, controller_fault;
static unsigned home_state[2], zero_writes[2], stop_writes[2], position_writes[2];
static bool queued;
static FDCAN_RxHeaderTypeDef rx_header;
static uint8_t rx_data[64];
uint32_t HAL_GetTick(void) { return now; }
void HAL_Delay(uint32_t ms) { now += ms; }
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g) { (void)p; assert(g->Mode == GPIO_MODE_INPUT); }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin) {
    (void)pin;
    unsigned i = p->slot;
    bool active = override_switch[i] >= 0 ? override_switch[i] : physical[i] * direction[i] >= 0;
    return active ? joints[i]->home.active_level : (GPIO_PinState)!joints[i]->home.active_level;
}
moteus_motor_t *moteus_init(FDCAN_HandleTypeDef *c, uint8_t id) {
    assert(id == 1 || id == 2);
    motors[id-1] = (moteus_motor_t){.id=id,.hfdcan=c};
    return &motors[id-1];
}
void moteus_deinit(moteus_motor_t *m) { (void)m; }
void moteus_set_auto_recover(moteus_motor_t *m, bool enabled) { (void)m; assert(!enabled); }
void moteus_set_query_resolution(moteus_motor_t *m, const moteus_query_resolution_t *q) { m->query_res=*q; }
void moteus_set_command_resolution(moteus_motor_t *m, const moteus_position_resolution_t *r) { m->cmd_res=*r; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *c, uint32_t fifo) { (void)c; (void)fifo; return queued; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *c, uint32_t fifo, FDCAN_RxHeaderTypeDef *h, uint8_t *d) {
    (void)c; (void)fifo; assert(queued); *h=rx_header; memcpy(d,rx_data,64); queued=false; return HAL_OK;
}

/* Decode emitted register commands independently, including varint 0x131.
 * Reset simulated limits when mode is written, as the controller does. */
HAL_StatusTypeDef moteus_send_raw(moteus_motor_t *motor, const moteus_can_frame_t *f) {
    unsigned i=motor->id-1;
    if (reject_tx) return HAL_ERROR;
    assert((f->id & ~0x8000U) == motor->id);
    float target=NAN, speed=NAN, accel=NAN, watchdog=NAN, torque=NAN;
    unsigned mode=MOTEUS_MODE_STOPPED, query_mask=0;
    bool position=false, exact=false;
    for (unsigned n=0;n<f->len;) {
        unsigned op=f->data[n++]; if(op==MOTEUS_OP_NOP) continue;
        unsigned count=op&3U, type=(op>>2)&3U;
        if(!count) count=f->data[n++];
        unsigned reg=f->data[n++];
        if(reg&0x80U) reg=(reg&0x7fU)|((unsigned)f->data[n++]<<7);
        bool read=(op&0xf0U)==0x10U;
        assert(read || (op&0xf0U)==0);
        unsigned width=type==3?4:1U<<type;
        for(unsigned k=0;k<count;k++,reg++) {
            if(read) { assert(reg<16); query_mask|=1U<<reg; continue; }
            float v=0;
            if(type==3) memcpy(&v,f->data+n,4); else { assert(width==1); v=f->data[n]; }
            n+=width;
            switch(reg) {
            case 0: mode=(unsigned)v; speed=accel=watchdog=NAN; if(mode==0) stop_writes[i]++; break;
            case 0x20: target=v; position=true; break;
            case 0x25: torque=v; break;
            case 0x27: watchdog=v; break;
            case 0x28: speed=v; break;
            case 0x29: accel=v; break;
            case 0x131:
                assert(v==0); zero_writes[i]++; exact=true;
                if(!ignore_zero) { offset[i]=physical[i]; home_state[i]=2; }
                break;
            default: break;
            }
        }
    }
    float velocity=0;
    if(position) {
        assert(mode==MOTEUS_MODE_POSITION && speed>0 && accel>0 && torque>0);
        assert(fabsf(watchdog-0.2f)<1e-6);
        ++position_writes[i];
        float delta=target+offset[i]-physical[i];
        float step=fmaxf(-speed*0.02f,fminf(speed*0.02f,delta));
        physical[i]+=step; velocity=step/0.02f;
    }
    if(exact) assert(!position);
    if(!query_mask || drop[i]) return HAL_OK;
    assert(query_mask==0xf00fU);
    memset(rx_data,MOTEUS_OP_NOP,64);
    unsigned n=0;
    rx_data[n++]=0x21; rx_data[n++]=0; rx_data[n++]=controller_fault?MOTEUS_MODE_FAULT:mode;
    rx_data[n++]=0x2f; rx_data[n++]=1;
    float values[]={physical[i]-offset[i],velocity,0};
    memcpy(rx_data+n,values,sizeof values); n+=sizeof values;
    rx_data[n++]=0x21; rx_data[n++]=12; rx_data[n++]=(uint8_t)home_state[i];
    rx_data[n++]=0x23; rx_data[n++]=13; rx_data[n++]=48; rx_data[n++]=25; rx_data[n++]=controller_fault?32:0;
    rx_header=(FDCAN_RxHeaderTypeDef){.Identifier=(i+1)<<8,.DataLength=13,.RxFrameType=FDCAN_DATA_FRAME};
    queued=true;
    HAL_FDCAN_RxFifo0Callback(&can,0);
    return HAL_OK;
}
static void tick(void) { now+=20; qdd_joint_update_all(); }
static void reset_case(int dir, bool active_high, bool initially_active) {
    for(unsigned i=0;i<2;i++) if(joints[i]) { qdd_joint_destroy(joints[i]); joints[i]=NULL; }
    now=0; queued=ignore_zero=reject_tx=controller_fault=false;
    memset(home_state,0,sizeof home_state); memset(zero_writes,0,sizeof zero_writes);
    memset(stop_writes,0,sizeof stop_writes); memset(position_writes,0,sizeof position_writes);
    for(unsigned i=0;i<2;i++) {
        direction[i]=(float)dir; physical[i]=(initially_active?0.002f:-0.02f)*dir;
        offset[i]=0; override_switch[i]=-1; drop[i]=false;
        QddHomeConfig c={&pins[i],1,active_high?GPIO_PIN_SET:GPIO_PIN_RESET,
            active_high?GPIO_PULLDOWN:GPIO_PULLUP,dir,0.02f,0.05f,1,0.1f,0.03f,20000,40};
        joints[i]=qdd_joint_init(&can,i+1,&c,1); assert(joints[i]);
    }
}
static void home_both(void) {
    assert(qdd_calibrate(joints[0]) && qdd_calibrate(joints[1]));
    for(unsigned n=0;n<900 && (!joints[0]->calibrated || !joints[1]->calibrated);n++) {
        tick(); assert(!qdd_joint_failed(joints[0]) && !qdd_joint_failed(joints[1]));
    }
    assert(joints[0]->calibrated && joints[1]->calibrated);
    assert(zero_writes[0]==1 && zero_writes[1]==1);
}
int main(void) {
    for(int dir=-1;dir<=1;dir+=2) for(unsigned high=0;high<2;high++) for(unsigned active=0;active<2;active++) {
        reset_case(dir,high,active); home_both();
        assert(qdd_send_pos_non_block(joints[0],-dir*0.02f)==HAL_OK);
        assert(qdd_send_pos_non_block(joints[1],-dir*0.01f)==HAL_OK);
        for(unsigned n=0;n<100;n++) tick();
        assert(!joints[0]->is_busy && !joints[1]->is_busy);
        float p; assert(qdd_read_pos(joints[0],&p) && fabsf(p+dir*0.02f)<0.001f);
        assert(qdd_send_pos_non_block(joints[0],dir*0.1f)==HAL_ERROR);
        assert(qdd_send_pos_non_block(joints[0],NAN)==HAL_ERROR);
        home_state[0]=0; tick(); tick(); assert(qdd_joint_failed(joints[0]));
        assert(joints[1]->state==QDD_IDLE);
    }
    reset_case(1,false,false); joints[0]->home.direction=0;
    assert(!qdd_calibrate(joints[0]) && position_writes[0]==0);
    reset_case(1,false,false); assert(qdd_send_pos_non_block(joints[0],0)==HAL_ERROR);
    assert(qdd_calibrate(joints[0])); drop[0]=true;
    for(unsigned n=0;n<8;n++) tick(); assert(qdd_joint_failed(joints[0]) && !zero_writes[0]);
    for(int stuck=0;stuck<=1;stuck++) {
        reset_case(1,false,stuck); override_switch[0]=stuck;
        assert(qdd_calibrate(joints[0]));
        for(unsigned n=0;n<900 && !qdd_joint_failed(joints[0]);n++) tick();
        assert(qdd_joint_failed(joints[0]) && !joints[0]->calibrated && !zero_writes[0]);
    }
    reset_case(1,false,false); ignore_zero=true; assert(qdd_calibrate(joints[0]));
    for(unsigned n=0;n<900 && !qdd_joint_failed(joints[0]);n++) tick();
    assert(qdd_joint_failed(joints[0]) && !joints[0]->calibrated);
    reset_case(1,false,false); joints[0]->home.timeout_ms=100; assert(qdd_calibrate(joints[0]));
    for(unsigned n=0;n<8;n++) tick(); assert(qdd_joint_failed(joints[0]));
    reset_case(1,false,false); assert(qdd_calibrate(joints[0]));
    while(joints[0]->state!=QDD_HOME_SEEK) tick();
    unsigned stops=stop_writes[0]; override_switch[0]=1; tick();
    assert(stop_writes[0]>stops && zero_writes[0]==0);
    override_switch[0]=0;
    for(unsigned n=0;n<4;n++) tick();
    assert(joints[0]->state==QDD_HOME_SEEK && !zero_writes[0]);
    override_switch[0]=-1;
    for(unsigned n=0;n<900 && !joints[0]->calibrated;n++) tick();
    assert(joints[0]->calibrated);
    reset_case(1,false,false); now=UINT32_MAX-100; home_both();
    reset_case(1,false,false); assert(qdd_calibrate(joints[0])); reject_tx=true; tick();
    assert(qdd_joint_failed(joints[0]));
    reset_case(1,false,false); assert(qdd_calibrate(joints[0])); controller_fault=true; tick(); tick();
    assert(qdd_joint_failed(joints[0]));
    for(unsigned i=0;i<2;i++) { qdd_joint_destroy(joints[i]); joints[i]=NULL; }
    puts("PASS: homing both directions/polarities, initial contact/backoff, zero verification, hold/moves, bounce, limits, faults, motor reset and clock rollover");
}
