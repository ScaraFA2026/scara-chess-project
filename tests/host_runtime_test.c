/* Integration test of the actual runtime dispatcher and protocol. Hardware
 * adapters below exist only in this test translation unit; no target mock path. */
#include "runtime_stubs/stm32g4xx_hal.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../mcu_src/scara_chess_embedded/Core/Src/app_runtime.c"

GPIO_TypeDef fake_gpio[3]; TIM_TypeDef fake_tim; RCC_TypeDef fake_rcc;
RNG_TypeDef fake_rng; CoreDebug_Type fake_core; DWT_Type fake_dwt;
uint32_t SystemCoreClock=170000000U;
FDCAN_HandleTypeDef hfdcan1; SPI_HandleTypeDef hspi3;
TIM_HandleTypeDef htim4={&fake_tim};
static uint32_t fake_now;
static unsigned actuator_calls, stop_calls, oled_mask_seen, rotary_start_calls, prepare_calls;
static QDDJoint_t joints[2]; static EndEffector_t effector;
static moteus_motor_t motors[2];
uint32_t HAL_GetTick(void){return fake_now;}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef*p,uint16_t pin){(void)p;(void)pin;return GPIO_PIN_RESET;}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef*t,uint32_t c){(void)t;(void)c;++rotary_start_calls;return HAL_OK;}
HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef*t,uint32_t c){(void)t;(void)c;return HAL_OK;}
void BSP_LED_Off(unsigned i){(void)i;}
void BSP_LED_Toggle(unsigned i){(void)i;}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef*a,FDCAN_FilterTypeDef*b){(void)a;(void)b;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef*a,uint32_t b,uint32_t c,uint32_t d,uint32_t e){(void)a;(void)b;(void)c;(void)d;(void)e;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef*a,uint32_t b,uint32_t c){(void)a;(void)b;(void)c;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef*a,uint32_t b,uint32_t c){(void)a;(void)b;(void)c;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef*a){(void)a;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef*a){(void)a;return HAL_OK;}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef*a,uint32_t b){(void)a;(void)b;return 0;}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef*a,uint32_t b,FDCAN_RxHeaderTypeDef*c,uint8_t*d){(void)a;(void)b;(void)c;(void)d;return HAL_ERROR;}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef*a){(void)a;return 0;}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef*a,FDCAN_TxHeaderTypeDef*b,uint8_t*c){(void)a;(void)b;(void)c;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef*a,FDCAN_ProtocolStatusTypeDef*b){(void)a;b->BusOff=0;return HAL_OK;}
void moteus_process_rx(const FDCAN_RxHeaderTypeDef*a,const uint8_t*b,uint32_t c){(void)a;(void)b;(void)c;}
OledStatus oled_init_mask(OledBank*b,const OledConfig*c,uint8_t m){(void)c;b->ready=true;b->selected_mask=m;oled_mask_seen=m;return OLED_OK;}
OledStatus oled_text(OledBank*b,OledId i,uint16_t x,uint16_t y,const char*s){(void)b;(void)i;(void)x;(void)y;(void)s;return OLED_OK;}
OledStatus oled_clear(OledBank*b,OledId i){(void)b;(void)i;return OLED_OK;}
OledStatus oled_refresh_row(OledBank*b,OledId i,uint8_t r){(void)b;(void)i;(void)r;return OLED_OK;}
void board_config_load(board_config_t*c){memset(c,0,sizeof(*c));}
void scara_init(Scara_t*s,const board_config_t*c){memset(s,0,sizeof(*s));s->config=*c;}
void scara_tick(Scara_t*s,uint32_t now){(void)s;(void)now;}
void scara_stop(Scara_t*s,motion_result_t reason){
    ++stop_calls;s->fault=reason;
    for(unsigned i=0;i<2;++i)if(s->joint[i]&&(s->joint[i]->holding||s->joint[i]->is_busy)){
        s->joint[i]->is_busy=false;s->joint[i]->holding=false;s->joint[i]->stop_pending=true;
    }
    if(s->ef)s->ef->result=reason;
}
motion_result_t scara_recover(Scara_t*s,uint32_t n){(void)n;s->fault=MOTION_OK;return MOTION_OK;}
motion_result_t scara_reference(Scara_t*s,unsigned i,uint32_t n){(void)n;return s->joint[i]->configured?MOTION_OK:MOTION_NOT_CONFIGURED;}
motion_result_t scara_move_xy(Scara_t*s,float a,float b,uint32_t n){(void)s;(void)a;(void)b;(void)n;++actuator_calls;return MOTION_OK;}
motion_result_t scara_status(Scara_t*s,uint32_t n){(void)n;return s->fault;}
bool scara_clearance(Scara_t*s,float h){return s->ef&&s->ef->position_valid&&s->ef->absolute_height>=h;}
uint32_t qdd_feedback_age(const QDDJoint_t*j,uint32_t n){(void)n;return j?1:UINT32_MAX;}
motion_result_t qdd_status(const QDDJoint_t*j,uint32_t n){(void)n;if(!j)return MOTION_NOT_CONFIGURED;return j->is_busy?MOTION_BUSY:j->fault;}
motion_result_t qdd_start(QDDJoint_t*j,float x,uint32_t n){(void)x;(void)n;++actuator_calls;j->is_busy=true;j->holding=true;return MOTION_OK;}
motion_result_t end_effector_probe(EndEffector_t*e){(void)e;return MOTION_OK;}
motion_result_t end_effector_prepare_driver(EndEffector_t*e){++prepare_calls;e->driver_ready=true;return MOTION_OK;}
motion_result_t end_effector_home(EndEffector_t*e,uint32_t n){(void)n;++actuator_calls;e->result=MOTION_BUSY;return MOTION_OK;}
motion_result_t end_effector_start_z(EndEffector_t*e,float z,uint32_t n){(void)z;(void)n;++actuator_calls;e->result=MOTION_BUSY;return MOTION_OK;}
motion_result_t end_effector_set_magnet(EndEffector_t*e,bool on){++actuator_calls;e->magnet_on=on;return MOTION_OK;}
motion_result_t sequence_start(scara_sequence_t*s,const float t[6],uint32_t n){(void)s;(void)t;(void)n;++actuator_calls;return MOTION_OK;}
motion_result_t sequence_tick(scara_sequence_t*s,uint32_t n){(void)n;return s->result;}

static hp_reply_t issue(hp_opcode_t op,uint32_t id,uint32_t arg) {
    hp_command_t c={.opcode=op,.session=10,.id=id,.arg=arg,.value={0.1f,0.2f,1,0.3f,0.4f,2}};
    uint8_t f[64];hp_reply_t r;
    assert(hp_encode_command(&c,f));assert(hp_receive(&host,f,64,dispatch,NULL,&r));return r;
}
static void fixture(void) {
    memset(&arm,0,sizeof(arm));memset(joints,0,sizeof(joints));memset(&effector,0,sizeof(effector));
    memset(motors,0,sizeof(motors));
    memset(&displays,0,sizeof(displays));memset((void*)&app_diagnostics,0,sizeof(app_diagnostics));
    armed=false;ready=false;stage=selected=active_axis=stop_mask=stop_started=0;active_op=0;
    tx_head=tx_count=0;actuator_calls=stop_calls=oled_mask_seen=rotary_start_calls=prepare_calls=0;fake_now=100;
    hp_init(&host,99);arm.joint[0]=&joints[0];arm.joint[1]=&joints[1];arm.ef=&effector;
    for(unsigned i=0;i<2;++i){
        joints[i].configured=true;joints[i].config.feedback_timeout_ms=100;joints[i].config.velocity_tolerance_rad_s=0.01f;
        joints[i].motor=&motors[i];joints[i].config.stop_policy=QDD_STOP_COAST;
        joints[i].config.motor_rev_per_joint_rev=1;joints[i].output_valid=true;joints[i].output_ms=fake_now;
        motors[i].result.mode=MOTEUS_MODE_STOPPED;
    }
    effector.configured=true;effector.result=MOTION_OK;effector.position_valid=true;effector.absolute_height=100;
    hp_reply_t r=issue(HP_OPEN_SESSION,1,99);assert(r.phase==HP_COMPLETE);
}
int main(void) {
    fixture();hp_reply_t r=issue(HP_ARM,2,1000);
    assert(r.result==MOTION_NOT_CONFIGURED&&!armed&&!actuator_calls);
    r=issue(HP_MOVE_Z,3,0);assert(r.result==MOTION_UNHOMED&&!actuator_calls);
    r=issue(HP_DIAG_SELECT,4,COMPONENT_OLED1);
#if APP_DIAGNOSTIC
    assert(r.result==MOTION_OK&&oled_mask_seen==2&&!actuator_calls);
    assert(selected==(COMPONENT_OLED1|COMPONENT_HOST));
    for(unsigned component=0;component<18;++component){
        assert(select_components(1UL<<component)==MOTION_OK);
        assert(selected==((1UL<<component)|COMPONENT_HOST)&&stage==0&&!actuator_calls);
    }
    assert(select_components(COMPONENT_ALL)==MOTION_OK&&!actuator_calls&&stage==0);
    assert(select_components(0)==MOTION_OK&&selected==COMPONENT_HOST&&!actuator_calls);
    rotary_start_calls=0;
    r=issue(HP_DIAG_SELECT,5,COMPONENT_ROTARY);assert(r.result==MOTION_OK&&rotary_start_calls==1&&!actuator_calls);
    r=issue(HP_DIAG_SELECT,6,1UL<<25);assert(r.result==MOTION_UNSUPPORTED&&!actuator_calls);
    r=issue(HP_DIAG_STAGE,7,1);assert(r.result==MOTION_OK&&stage==1&&!actuator_calls);
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    r=issue(HP_ARM,8,1000);assert(r.result==MOTION_INVALID&&!armed);
    r=issue(HP_DIAG_STAGE,9,2);assert(r.result==MOTION_OK&&!actuator_calls);
    r=issue(HP_ARM,10,1000);assert(r.result==MOTION_OK&&armed&&!actuator_calls);
    r=issue(HP_MOVE_JOINT,11,0);assert(r.result==MOTION_NOT_CONFIGURED&&!actuator_calls);
    r=issue(HP_MOVE_Z,12,0);assert(r.result==MOTION_NOT_CONFIGURED&&!actuator_calls);
    r=issue(HP_MAGNET,13,1);assert(r.result==MOTION_NOT_CONFIGURED&&!actuator_calls);
#else
    assert(r.result==MOTION_UNSUPPORTED&&!displays.ready&&!actuator_calls);
    r=issue(HP_DIAG_STAGE,5,3);assert(r.result==MOTION_UNSUPPORTED&&stage==0);
#endif
    fixture();selected=COMPONENT_QDD0|COMPONENT_ENCODER0|COMPONENT_HOST;arm.selected=selected;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;arm.config.sequence.confirmed=true;
    arm.config.sequence.clearance_mm=50;stage=2;
    r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK&&!actuator_calls);
    r=issue(HP_MOVE_JOINT,3,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==1&&host.active_id==3);
    r=issue(HP_MOVE_JOINT,3,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==1);
    r=issue(HP_MOVE_JOINT,4,1);assert(r.result==MOTION_BUSY&&actuator_calls==1);
    r=issue(HP_STOP,5,0);assert(r.phase==HP_ACCEPTED&&stop_calls==1&&!armed&&host.active_id==5);
    assert(!(r.flags&1U));
    r=issue(HP_STOP,5,0);assert(r.phase==HP_ACCEPTED&&stop_calls==1);
    uint32_t original_stop_started=stop_started;
    fake_now+=300;
    r=issue(HP_STOP,6,0);assert(r.phase==HP_ACCEPTED&&stop_calls==1&&host.active_id==6);
    assert(stop_started==original_stop_started);
    r=issue(HP_STOP,5,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_DEVICE_FAULT&&stop_calls==1);
    supervise(fake_now);assert(host.active_id==6); // no acknowledgement yet
    r=issue(HP_MOVE_JOINT,3,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_DEVICE_FAULT&&actuator_calls==1);
    joints[0].stop_acknowledged=true;joints[0].output_velocity_rad_s=0;
    joints[0].output_valid=false;supervise(fake_now);assert(host.active_id==6);
    joints[0].output_valid=true;supervise(fake_now);assert(host.active_id==6); // stale sample
    joints[0].output_ms=fake_now;motors[0].result.fault=1;supervise(fake_now);assert(host.active_id==6);
    motors[0].result.fault=0;motors[0].result.mode=MOTEUS_MODE_POSITION;supervise(fake_now);assert(host.active_id==6);
    motors[0].result.mode=MOTEUS_MODE_STOPPED;motors[0].result.velocity=NAN;supervise(fake_now);assert(host.active_id==6);
    motors[0].result.velocity=1;supervise(fake_now);assert(host.active_id==6);
    motors[0].result.velocity=0;
    supervise(fake_now);assert(!host.active_id);
    r=issue(HP_STOP,6,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_OK&&stop_calls==1);
    r=issue(HP_MOVE_JOINT,4,1);assert(r.result==MOTION_BUSY&&actuator_calls==1);
    fixture();selected=COMPONENT_Z|COMPONENT_HOST;arm.selected=selected;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    r=issue(HP_ARM,2,50);assert(r.result==MOTION_OK);
    r=issue(HP_MOVE_Z,3,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==1);
    fake_now+=51;supervise(fake_now);assert(!armed&&!host.active_id&&arm.fault==MOTION_TIMEOUT);
    r=issue(HP_MOVE_Z,3,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_TIMEOUT&&actuator_calls==1);
    fixture();joints[0].holding=true;
    r=issue(HP_STOP,2,0);assert(r.phase==HP_ACCEPTED&&stop_calls==1);
    original_stop_started=stop_started;fake_now+=1999;
    r=issue(HP_STOP,3,0);assert(r.phase==HP_ACCEPTED&&stop_calls==1&&stop_started==original_stop_started);
    ++fake_now;supervise(fake_now);assert(!host.active_id);
    r=issue(HP_STOP,3,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_TIMEOUT);
    // New IDs renew an existing lease during motion; old IDs cannot refresh it.
    fixture();selected=COMPONENT_Z|COMPONENT_HOST;arm.selected=selected;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    r=issue(HP_ARM,2,50);assert(r.result==MOTION_OK);
    r=issue(HP_MOVE_Z,3,0);assert(r.phase==HP_ACCEPTED);
    fake_now+=40;r=issue(HP_ARM,4,50);
    assert(r.phase==HP_COMPLETE&&r.result==MOTION_OK&&host.active_id==3&&lease_started==fake_now);
    uint32_t renewed_at=lease_started;fake_now+=10;
    r=issue(HP_ARM,2,50);assert(r.phase==HP_COMPLETE&&lease_started==renewed_at);
    fake_now=renewed_at+51;r=issue(HP_ARM,5,50);
    assert(r.result==MOTION_TIMEOUT&&!armed&&!host.active_id&&actuator_calls==1);
    r=issue(HP_ARM,6,50);assert(r.result==MOTION_TIMEOUT&&!armed);
    fixture();joints[0].holding=true;
    r=issue(HP_STOP,2,0);assert(r.phase==HP_ACCEPTED&&!armed);
    r=issue(HP_ARM,3,1000);assert(r.result==MOTION_BUSY&&!armed&&host.active_id==2);
    fixture();r=issue(HP_PREPARE_Z,2,0);assert(r.result==MOTION_NOT_CONFIGURED&&!prepare_calls);
    selected=COMPONENT_Z|COMPONENT_HOST;arm.selected=selected;
    r=issue(HP_PREPARE_Z,3,0);assert(r.result==MOTION_OK&&prepare_calls==1&&!actuator_calls&&effector.driver_ready);
    r=issue(HP_PREPARE_Z,3,0);assert(r.result==MOTION_OK&&prepare_calls==1);
    armed=true;r=issue(HP_PREPARE_Z,4,0);assert(r.result==MOTION_BUSY&&prepare_calls==1);
    fixture();selected=COMPONENT_Z|COMPONENT_HALL2|COMPONENT_HOST;arm.selected=selected;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
    r=issue(HP_HOME_Z,3,0);assert(r.result==MOTION_NOT_CONFIGURED&&!prepare_calls&&!actuator_calls);
    // poll_can dispatches before supervise: every fresh actuator request must
    // check expiration itself, including magnet release while carrying a piece.
    const hp_opcode_t actions[]={HP_HOME_Z,HP_MOVE_Z,HP_MOVE_JOINT,HP_MOVE_XY,HP_PICK_PLACE,HP_MAGNET,HP_MAGNET};
    for(unsigned i=0;i<sizeof(actions)/sizeof(actions[0]);++i){
        fixture();selected=COMPONENT_ALL;arm.selected=selected;stage=3;
        arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
        arm.config.sequence.confirmed=true;arm.config.sequence.clearance_mm=50;
        effector.driver_ready=true;effector.magnet_on=(i==6);
        r=issue(HP_ARM,2,50);assert(r.result==MOTION_OK);
        fake_now+=50; // exact expiry boundary, with no supervise call
        r=issue(actions[i],3,i==5?1:0);
        assert(r.phase==HP_REJECTED&&r.result==MOTION_TIMEOUT&&!armed&&!host.active_id);
        assert(!actuator_calls&&!prepare_calls&&stop_calls==1&&!(r.flags&1U));
        assert(effector.magnet_on==(i==6));
    }
    // Long driver preparation must not starve an already outstanding QDD stop.
    for(unsigned axis=0;axis<2;++axis)for(unsigned state=0;state<3;++state){
        fixture();selected=COMPONENT_Z|COMPONENT_QDD0|COMPONENT_QDD1|COMPONENT_HOST;arm.selected=selected;
        joints[axis].holding=state==0;joints[axis].is_busy=state==1;joints[axis].stop_pending=state==2;
        r=issue(HP_PREPARE_Z,2,0);assert(r.result==MOTION_BUSY&&!prepare_calls&&!actuator_calls);
        joints[axis].holding=joints[axis].is_busy=joints[axis].stop_pending=false;
        r=issue(HP_PREPARE_Z,3,0);assert(r.result==MOTION_OK&&prepare_calls==1&&!actuator_calls);
    }
    printf("runtime %s: selection isolation, gating, lease, duplicate/STOP lifecycle passed\n",APP_DIAGNOSTIC?"diagnostic":"production");
    return 0;
}
