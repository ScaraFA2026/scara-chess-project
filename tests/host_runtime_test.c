/* Integration test of the actual runtime dispatcher and protocol. Hardware
 * adapters below exist only in this test translation unit; no target mock path. */
#include "runtime_stubs/stm32g4xx_hal.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../mcu_src/scara_chess_embedded/Core/Src/app_runtime.c"

GPIO_TypeDef fake_gpio[3]; TIM_TypeDef fake_tim, fake_tim3; RCC_TypeDef fake_rcc;
RNG_TypeDef fake_rng; CoreDebug_Type fake_core; DWT_Type fake_dwt;
uint32_t SystemCoreClock=170000000U;
uint32_t fake_primask;
FDCAN_HandleTypeDef hfdcan1; SPI_HandleTypeDef hspi3;
TIM_HandleTypeDef htim4={&fake_tim};
static uint32_t fake_now;
static unsigned actuator_calls, stop_calls, oled_mask_seen, rotary_start_calls, prepare_calls, sequence_ticks;
static QDDJoint_t joints[2]; static EndEffector_t effector; static RotationAxis_t rotation;
static moteus_motor_t motors[2];
static motion_result_t active_validation_result[2],ef_validation_result,rotation_validation_result;
static bool rx_pending;
static bool stop_confirmation[2];
static uint8_t rx_packet[64];
static uint32_t bus_off, service_delay_ms;
static HAL_StatusTypeDef bus_status_result;
uint32_t HAL_GetTick(void){return fake_now;}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef*p,uint16_t pin){return (p->value&pin)?GPIO_PIN_SET:GPIO_PIN_RESET;}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef*t,uint32_t c){(void)t;(void)c;++rotary_start_calls;return HAL_OK;}
HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef*t,uint32_t c){(void)t;(void)c;return HAL_OK;}
void board_status_led_off(void){}
void board_status_led_toggle(void){}
void led_strip_init(void){}
bool led_strip_set_status(uint8_t r,uint8_t g,uint8_t b){(void)r;(void)g;(void)b;return true;}
void led_strip_tick(uint32_t n){(void)n;}
void led_strip_stop(void){}
bool led_strip_healthy(void){return true;}
motion_result_t led_strip_last_result(void){return MOTION_OK;}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef*a,FDCAN_FilterTypeDef*b){(void)a;(void)b;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef*a,uint32_t b,uint32_t c,uint32_t d,uint32_t e){(void)a;(void)b;(void)c;(void)d;(void)e;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef*a,uint32_t b,uint32_t c){(void)a;(void)b;(void)c;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef*a,uint32_t b,uint32_t c){(void)a;(void)b;(void)c;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef*a){(void)a;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef*a){(void)a;return HAL_OK;}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef*a,uint32_t b){(void)a;return b==FDCAN_RX_FIFO1&&rx_pending?1U:0U;}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef*a,uint32_t b,FDCAN_RxHeaderTypeDef*c,uint8_t*d){
    (void)a;assert(b==FDCAN_RX_FIFO1&&rx_pending);rx_pending=false;
    *c=(FDCAN_RxHeaderTypeDef){.Identifier=HP_REQUEST_CAN_ID,.IdType=FDCAN_STANDARD_ID,
        .RxFrameType=FDCAN_DATA_FRAME,.FDFormat=FDCAN_FD_CAN,.DataLength=FDCAN_DLC_BYTES_64};
    memcpy(d,rx_packet,64);return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef*a){(void)a;return 0;}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef*a,FDCAN_TxHeaderTypeDef*b,uint8_t*c){(void)a;(void)b;(void)c;return HAL_OK;}
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef*a,FDCAN_ProtocolStatusTypeDef*b){(void)a;b->BusOff=bus_off;return bus_status_result;}
void moteus_process_rx(const FDCAN_RxHeaderTypeDef*a,const uint8_t*b,uint32_t c){(void)a;(void)b;(void)c;}
OledStatus oled_init_mask(OledBank*b,const OledConfig*c,uint8_t m){(void)c;b->ready=true;b->selected_mask=m;oled_mask_seen=m;return OLED_OK;}
OledStatus oled_text(OledBank*b,OledId i,uint16_t x,uint16_t y,const char*s){(void)b;(void)i;(void)x;(void)y;(void)s;return OLED_OK;}
OledStatus oled_clear(OledBank*b,OledId i){(void)b;(void)i;return OLED_OK;}
OledStatus oled_refresh_row(OledBank*b,OledId i,uint8_t r){(void)b;(void)i;(void)r;return OLED_OK;}
void board_config_load(board_config_t*c){memset(c,0,sizeof(*c));}
void scara_init(Scara_t*s,const board_config_t*c){memset(s,0,sizeof(*s));s->config=*c;}
void scara_tick(Scara_t*s,uint32_t now){(void)s;(void)now;fake_now+=service_delay_ms;}
void scara_stop(Scara_t*s,motion_result_t reason){
    ++stop_calls;s->fault=reason;
    for(unsigned i=0;i<2;++i)if(s->joint[i]&&(s->joint[i]->holding||s->joint[i]->is_busy||s->joint[i]->stop_required)){
        s->joint[i]->is_busy=false;s->joint[i]->holding=false;s->joint[i]->stop_pending=true;
    }
    if(s->ef){s->ef->result=reason;s->ef->position_valid=false;}
    if(s->rotation){s->rotation->result=reason;s->rotation->position_valid=false;}
}
motion_result_t scara_recover(Scara_t*s,uint32_t n){(void)n;s->fault=MOTION_OK;if(s->ef)s->ef->result=MOTION_UNHOMED;if(s->rotation)s->rotation->result=MOTION_UNHOMED;return MOTION_OK;}
motion_result_t scara_reference(Scara_t*s,unsigned i,uint32_t n){(void)n;return s->joint[i]->configured?MOTION_OK:MOTION_NOT_CONFIGURED;}
motion_result_t scara_move_xy(Scara_t*s,float a,float b,uint32_t n){(void)s;(void)a;(void)b;(void)n;++actuator_calls;return MOTION_OK;}
motion_result_t scara_status(Scara_t*s,uint32_t n){(void)n;return s->fault;}
bool scara_clearance(Scara_t*s,float h){return s->ef&&s->ef->position_valid&&s->ef->absolute_height>=h;}
bool qdd_stop_confirmed(const QDDJoint_t*j,uint32_t n){(void)n;return stop_confirmation[j-joints];}
motion_result_t qdd_validate_active(const QDDJoint_t*j,uint32_t n){
    (void)n;assert(j==&joints[0]||j==&joints[1]);return active_validation_result[j-joints];
}
uint32_t qdd_feedback_age(const QDDJoint_t*j,uint32_t n){(void)n;return j?1:UINT32_MAX;}
motion_result_t qdd_status(const QDDJoint_t*j,uint32_t n){(void)n;if(!j)return MOTION_NOT_CONFIGURED;return j->is_busy?MOTION_BUSY:j->fault;}
motion_result_t qdd_start(QDDJoint_t*j,float x,uint32_t n){(void)x;(void)n;++actuator_calls;j->is_busy=true;j->holding=true;return MOTION_OK;}
motion_result_t end_effector_validate_active(const EndEffector_t*e,uint32_t n){
    (void)n;assert(e==&effector);return ef_validation_result;
}
motion_result_t end_effector_probe(EndEffector_t*e){(void)e;return MOTION_OK;}
motion_result_t end_effector_prepare_driver(EndEffector_t*e){++prepare_calls;e->driver_ready=true;return MOTION_OK;}
motion_result_t end_effector_home(EndEffector_t*e,uint32_t n){(void)n;++actuator_calls;e->position_valid=false;e->result=MOTION_BUSY;return MOTION_OK;}
motion_result_t end_effector_start_z(EndEffector_t*e,float z,uint32_t n){(void)z;(void)n;++actuator_calls;e->result=MOTION_BUSY;return MOTION_OK;}
motion_result_t end_effector_set_magnet(EndEffector_t*e,bool on){++actuator_calls;e->magnet_on=on;return MOTION_OK;}
motion_result_t sequence_start(scara_sequence_t*s,const float t[6],uint32_t n){(void)s;(void)t;(void)n;++actuator_calls;return MOTION_OK;}
motion_result_t sequence_start_oriented(scara_sequence_t*s,const float t[6],float p,float q,uint32_t n){(void)p;(void)q;return sequence_start(s,t,n);}
motion_result_t rotation_validate_active(const RotationAxis_t*a,uint32_t n){(void)n;assert(a==&rotation);return rotation_validation_result;}
motion_result_t rotation_prepare_driver(RotationAxis_t*a){++prepare_calls;a->driver_ready=true;return MOTION_OK;}
motion_result_t rotation_home(RotationAxis_t*a,uint32_t n){(void)n;++actuator_calls;a->position_valid=false;a->result=MOTION_BUSY;return MOTION_OK;}
motion_result_t rotation_start(RotationAxis_t*a,float angle,uint32_t n){(void)angle;(void)n;++actuator_calls;a->enabled=true;a->result=MOTION_BUSY;return MOTION_OK;}
motion_result_t scara_move_rotation(Scara_t*s,float angle,uint32_t n){return rotation_start(s->rotation,angle,n);}
motion_result_t sequence_tick(scara_sequence_t*s,uint32_t n){(void)n;++sequence_ticks;return s->result;}

static hp_reply_t issue(hp_opcode_t op,uint32_t id,uint32_t arg) {
    hp_command_t c={.opcode=op,.session=10,.id=id,.boot_token=(op==HP_STATUS||op==HP_APP_STATUS)?0:host.boot_token,
        .arg=arg,.value={0.1f,0.2f,1,0.3f,0.4f,2}};
    uint8_t f[64];hp_reply_t r;
    assert(hp_encode_command(&c,f));assert(hp_receive(&host,f,64,dispatch,NULL,&r));return r;
}
static void fixture(void) {
    memset(&arm,0,sizeof(arm));memset(joints,0,sizeof(joints));memset(&effector,0,sizeof(effector));memset(&rotation,0,sizeof(rotation));
    memset(motors,0,sizeof(motors));memset(stop_confirmation,0,sizeof stop_confirmation);
    memset(active_validation_result,0,sizeof(active_validation_result));ef_validation_result=rotation_validation_result=MOTION_OK;
    memset(&displays,0,sizeof(displays));memset((void*)&app_diagnostics,0,sizeof(app_diagnostics));
    app_game_init(&game);memset(&ui,0,sizeof(ui));inputs_ready=false;input_selection=0;
    source_square=destination_square=0;labels_valid=local_stop_wait=false;fake_primask=0;
    memset(fake_gpio,0xff,sizeof(fake_gpio));
    armed=false;ready=false;stage=selected=active_axis=stop_mask=stop_started=0;active_op=0;
    tx_head=tx_count=0;actuator_calls=stop_calls=oled_mask_seen=rotary_start_calls=prepare_calls=sequence_ticks=0;fake_now=100;
    rx_pending=false;bus_off=service_delay_ms=0;bus_status_result=HAL_OK;bus_healthy=true;
    last_tick_ms=fake_now;last_cycles=0;fake_dwt.CYCCNT=0;
    hp_init(&host,99);arm.joint[0]=&joints[0];arm.joint[1]=&joints[1];arm.ef=&effector;arm.rotation=&rotation;
    for(unsigned i=0;i<2;++i){
        joints[i].configured=true;joints[i].calibrated=true;arm.encoder[i].calibration.valid=true;joints[i].config.feedback_timeout_ms=100;joints[i].config.velocity_tolerance_rad_s=0.01f;
        joints[i].motor=&motors[i];joints[i].config.stop_policy=QDD_STOP_COAST;
        joints[i].config.motor_rev_per_joint_rev=1;joints[i].output_valid=true;joints[i].output_ms=fake_now;
        motors[i].result.mode=MOTEUS_MODE_STOPPED;motors[i].result.valid_fields=MOTEUS_FEEDBACK_REQUIRED;
    }
    rotation.configured=true;rotation.driver_ready=true;rotation.position_valid=true;rotation.result=MOTION_OK;
    effector.magnet_configured=true;effector.configured=true;effector.result=MOTION_OK;effector.position_valid=true;effector.absolute_height=100;
    reset_inputs();
    hp_reply_t r=issue(HP_OPEN_SESSION,1,99);assert(r.phase==HP_COMPLETE);
}
static void make_game_playing(void) {
    update_game(fake_now);update_game(fake_now);
    assert(game.state==APP_GAME_DIFFICULTY);
    assert(game_event(APP_GAME_EVENT_CONFIRM,0)==MOTION_OK);
    assert(game_event(APP_GAME_EVENT_START,0)==MOTION_OK);
    assert(app_game_can_dispatch(&game));
}
static void test_application_integration(void);
int main(void) {
    fixture();hp_reply_t r=issue(HP_ARM,2,1000);
    assert(r.result==MOTION_NOT_CONFIGURED&&!armed&&!actuator_calls);
    r=issue(HP_MOVE_Z,3,0);assert(r.result==MOTION_UNHOMED&&!actuator_calls);
    r=issue(HP_DIAG_SELECT,4,COMPONENT_OLED1);
#if APP_DIAGNOSTIC
    assert(r.result==MOTION_OK&&oled_mask_seen==2&&!actuator_calls);
    assert(selected==(COMPONENT_OLED1|COMPONENT_HOST));
    for(unsigned component=0;component<21;++component){
        assert(select_components(1UL<<component)==MOTION_OK);
        assert(selected==((1UL<<component)|COMPONENT_HOST)&&stage==0&&!actuator_calls);
    }
    assert(select_components(COMPONENT_ALL)==MOTION_OK&&!actuator_calls&&stage==0);
    assert(select_components(0)==MOTION_OK&&selected==COMPONENT_HOST&&!actuator_calls);
    rotary_start_calls=0;
    r=issue(HP_DIAG_SELECT,5,COMPONENT_ROTARY);assert(r.result==MOTION_OK&&(input_selection&UI_INPUTS_ROTARY)&&!actuator_calls);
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
    /* Full measured proof predicates are exercised with real QDD code in
     * test_qdd.c; this mock checks that runtime waits for that shared result. */
    supervise(fake_now);assert(host.active_id==6);
    stop_confirmation[0]=true;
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
    // A previous TX/ACK failure can leave only the persistent obligation.
    // Every new STOP must retain that joint, while consecutive identities do
    // not resend or extend the outstanding request's deadline.
    fixture();joints[0].stop_required=true;
    r=issue(HP_STOP,2,0);assert(r.phase==HP_ACCEPTED&&stop_mask==1&&stop_calls==1&&!armed);
    original_stop_started=stop_started;fake_now+=2;
    r=issue(HP_STOP,3,0);assert(r.phase==HP_ACCEPTED&&stop_mask==1&&stop_calls==1&&stop_started==original_stop_started);
    supervise(fake_now);assert(host.active_id==3);
    stop_confirmation[0]=true;supervise(fake_now);assert(!host.active_id);
    r=issue(HP_STOP,3,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_OK);
    fixture();joints[0].stop_required=true;
    r=issue(HP_STOP,2,0);assert(r.phase==HP_ACCEPTED);
    fake_now+=2000;supervise(fake_now);assert(!host.active_id);
    r=issue(HP_STOP,2,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_TIMEOUT);
    r=issue(HP_STOP,3,0);assert(r.phase==HP_ACCEPTED&&stop_calls==2&&stop_mask==1&&stop_started==fake_now);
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
    selected=COMPONENT_QDD0|COMPONENT_Z|COMPONENT_HOST;active_validation_result[0]=MOTION_INVALID;ef_validation_result=MOTION_STALE;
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
        fixture();selected=COMPONENT_ALL;arm.selected=selected;
        arm.config.rocker_confirmed=true;arm.config.rocker_run_level=GPIO_PIN_SET;reset_inputs();stage=3;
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
    // Each rejection from the shared QDD validator must block every output
    // operation and lease renewal before supervision consumes the feedback.
    const motion_result_t validation_errors[]={MOTION_INVALID,MOTION_COMM,MOTION_STALE,MOTION_TIMEOUT,MOTION_DEVICE_FAULT};
    for(unsigned axis=0;axis<2;++axis)for(unsigned observed=0;observed<sizeof(validation_errors)/sizeof(validation_errors[0]);++observed)
    for(unsigned i=0;i<sizeof(actions)/sizeof(actions[0])+1;++i){
        fixture();selected=COMPONENT_ALL;arm.selected=selected;
        arm.config.rocker_confirmed=true;arm.config.rocker_run_level=GPIO_PIN_SET;reset_inputs();stage=3;
        arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
        arm.config.sequence.confirmed=true;arm.config.sequence.clearance_mm=50;
        effector.driver_ready=true;effector.magnet_on=(i==6);
        r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
        active_validation_result[axis]=validation_errors[observed];
        bool renew=i==sizeof(actions)/sizeof(actions[0]);
        r=issue(renew?HP_ARM:actions[i],3,renew?1000:i==5?1:0);
        assert(r.phase==HP_REJECTED&&r.result==validation_errors[observed]&&!armed&&!host.active_id);
        assert(!actuator_calls&&!prepare_calls&&stop_calls==1&&!(r.flags&1U));
        assert(effector.magnet_on==(i==6));
    }
    // The Z validator protects every output/renewal even when no QDD is selected.
    for(unsigned error=0;error<sizeof(validation_errors)/sizeof(validation_errors[0]);error++)
    for(unsigned i=0;i<sizeof(actions)/sizeof(actions[0])+1;i++) {
        fixture();selected=COMPONENT_Z|COMPONENT_MAGNET|COMPONENT_HOST;arm.selected=selected;stage=3;
        arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
        effector.driver_ready=true;effector.magnet_on=(i==6);
        r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
        ef_validation_result=validation_errors[error];
        bool renew=i==sizeof(actions)/sizeof(actions[0]);
        r=issue(renew?HP_ARM:actions[i],3,renew?1000:i==5?1:0);
        assert(r.phase==HP_REJECTED&&r.result==validation_errors[error]&&!armed&&!host.active_id);
        assert(!actuator_calls&&!prepare_calls&&stop_calls==1&&!(r.flags&1U));
        assert(effector.magnet_on==(i==6));
    }
    // A successful SPI job can cross a health/deadline boundary after the EF
    // tick. Supervision must revalidate before advancing an active sequence.
    for(unsigned error=0;error<sizeof(validation_errors)/sizeof(validation_errors[0]);error++) {
        fixture();selected=COMPONENT_ALL;arm.selected=selected;
        arm.config.rocker_confirmed=true;arm.config.rocker_run_level=GPIO_PIN_SET;reset_inputs();stage=3;
        arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
        arm.config.sequence.confirmed=true;arm.config.sequence.clearance_mm=50;
        effector.driver_ready=effector.enabled=effector.magnet_on=true;
        r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
        make_game_playing();r=issue(HP_PICK_PLACE,3,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==1);
        arm.sequence.result=MOTION_BUSY;
        assert(effector.result==MOTION_OK);
        ef_validation_result=validation_errors[error];
        supervise(fake_now);
        assert(!armed&&!host.active_id&&arm.fault==validation_errors[error]);
        assert(!sequence_ticks&&actuator_calls==1&&stop_calls==1&&effector.magnet_on);
        r=issue(HP_PICK_PLACE,3,0);
        assert(r.phase==HP_COMPLETE&&r.result==validation_errors[error]);
    }
    // Fresh selected-QDD validation must precede standalone Z completion and
    // sequence advancement even while the cached joint fault remains healthy.
    const hp_opcode_t completed_ops[]={HP_MOVE_Z,HP_PICK_PLACE};
    for(unsigned axis=0;axis<2;++axis)
    for(unsigned error=0;error<sizeof(validation_errors)/sizeof(validation_errors[0]);error++)
    for(unsigned op=0;op<sizeof(completed_ops)/sizeof(completed_ops[0]);op++) {
        fixture();selected=COMPONENT_ALL;arm.selected=selected;
        arm.config.rocker_confirmed=true;arm.config.rocker_run_level=GPIO_PIN_SET;reset_inputs();stage=3;
        arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
        arm.config.sequence.confirmed=true;arm.config.sequence.clearance_mm=50;
        effector.driver_ready=effector.enabled=effector.magnet_on=true;
        r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
        if(completed_ops[op]==HP_PICK_PLACE) {
            make_game_playing();
        }
        r=issue(completed_ops[op],3,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==1);
        effector.result=arm.sequence.result=MOTION_OK;
        assert(joints[axis].fault==MOTION_OK);
        active_validation_result[axis]=validation_errors[error];
        supervise(fake_now);
        assert(!armed&&!host.active_id&&arm.fault==validation_errors[error]);
        assert(!sequence_ticks&&actuator_calls==1&&stop_calls==1&&effector.magnet_on);
        r=issue(completed_ops[op],3,0);
        assert(r.phase==HP_COMPLETE&&r.result==validation_errors[error]);
    }
    // Unselected Z retains the existing cached-fault policy during supervision.
    fixture();selected=COMPONENT_MAGNET|COMPONENT_HOST;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    effector.enabled=true;ef_validation_result=MOTION_STALE;
    r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
    supervise(fake_now);assert(armed&&arm.fault==MOTION_OK&&!stop_calls);
    effector.result=MOTION_COMM;
    supervise(fake_now);assert(!armed&&arm.fault==MOTION_COMM&&stop_calls==1);
    fixture();selected=COMPONENT_MAGNET|COMPONENT_HOST;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    ef_validation_result=MOTION_STALE; /* Unselected Z does not gate this diagnostic. */
    r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
    r=issue(HP_MAGNET,3,1);assert(r.result==MOTION_OK&&actuator_calls==1&&effector.magnet_on);
    // Long driver preparation must not starve an already outstanding QDD stop.
    for(unsigned axis=0;axis<2;++axis)for(unsigned state=0;state<4;++state){
        fixture();selected=COMPONENT_Z|COMPONENT_QDD0|COMPONENT_QDD1|COMPONENT_HOST;arm.selected=selected;
        joints[axis].holding=state==0;joints[axis].is_busy=state==1;joints[axis].stop_pending=state==2;joints[axis].stop_required=state==3;
        r=issue(HP_PREPARE_Z,2,0);assert(r.result==MOTION_BUSY&&!prepare_calls&&!actuator_calls);
        joints[axis].holding=joints[axis].is_busy=joints[axis].stop_pending=joints[axis].stop_required=false;
        r=issue(HP_PREPARE_Z,3,0);assert(r.result==MOTION_OK&&prepare_calls==1&&!actuator_calls);
    }
    // Fresh telemetry must reflect the result, not the state before dispatch.
    fixture();arm.fault=MOTION_TIMEOUT;r=issue(HP_RECOVER,2,0);
    assert(r.result==MOTION_OK&&(r.detail>>24)==MOTION_OK);
    selected=COMPONENT_Z|COMPONENT_HALL2|COMPONENT_HOST;arm.selected=selected;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;effector.driver_ready=true;
    r=issue(HP_ARM,3,1000);assert(r.result==MOTION_OK);
    r=issue(HP_HOME_Z,4,0);assert(r.phase==HP_ACCEPTED&&!(r.flags&4U)&&!effector.position_valid);
    // Old/unselected observations must not appear as current host measurements.
    fixture();selected=COMPONENT_ENCODER0|COMPONENT_HOST;joints[0].output_rad=0.25f;
    r=issue(HP_STATUS,0,0);assert(r.value[0]==0.25f);
    fake_now+=100;r=issue(HP_STATUS,0,0);assert(isnan(r.value[0]));
    joints[0].output_ms=fake_now;selected=COMPONENT_HOST;
    r=issue(HP_STATUS,0,0);assert(isnan(r.value[0]));
    selected=COMPONENT_ENCODER0|COMPONENT_HOST;arm.encoder[0].valid=true;
    arm.encoder[0].raw=1234;arm.encoder[0].sample_ms=fake_now;
    r=issue(HP_PROBE,2,0);assert(r.value[0]==1234);
    fake_now+=21;r=issue(HP_PROBE,3,0);assert(isnan(r.value[0]));
    // A failed, unselected QDD must not prevent an independent magnet test.
    fixture();selected=COMPONENT_MAGNET|COMPONENT_HOST;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    joints[0].fault=joints[0].observed_fault=MOTION_DEVICE_FAULT;
    active_validation_result[0]=MOTION_DEVICE_FAULT;
    motors[0].invalid_rx_count++;
    r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
    supervise(fake_now);assert(armed&&arm.fault==MOTION_OK);
    selected|=COMPONENT_QDD0;supervise(fake_now);assert(!armed&&arm.fault==MOTION_DEVICE_FAULT);
    // Actual FIFO dispatch checks bus-off/status failure before a queued magnet request.
    for(unsigned failure=0;failure<2;++failure){
        fixture();selected=COMPONENT_MAGNET|COMPONENT_HOST;stage=2;
        arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
        r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
        hp_command_t c={.opcode=HP_MAGNET,.session=10,.id=3,.boot_token=99,.arg=1};
        assert(hp_encode_command(&c,rx_packet));rx_pending=true;
        if(failure)bus_status_result=HAL_ERROR;else bus_off=1;
        poll_can();assert(!rx_pending&&!armed&&!actuator_calls&&!effector.magnet_on);
        assert(arm.fault==MOTION_COMM);
        r=issue(HP_RECOVER,4,0);assert(r.result==MOTION_COMM);
        r=issue(HP_ARM,5,1000);assert(r.result==MOTION_COMM&&!armed);
    }
    // A long gap hidden by CYCCNT wrap still faults, as does a slow service
    // iteration before a ready-to-complete action can be reported successful.
    for(unsigned during=0;during<2;++during){
        fixture();selected=COMPONENT_Z|COMPONENT_HOST;arm.selected=selected;stage=2;
        arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
        r=issue(HP_ARM,2,60000);assert(r.result==MOTION_OK);
        r=issue(HP_MOVE_Z,3,0);assert(r.phase==HP_ACCEPTED);
        effector.result=MOTION_OK;
        if(during)service_delay_ms=21;else fake_now+=26000;
        app_tick();assert(!armed&&!host.active_id&&arm.fault==MOTION_TIMEOUT);
        r=issue(HP_MOVE_Z,3,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_TIMEOUT);
        assert(app_diagnostics.loop_overruns==1);
    }
    // HOLD mode/status/velocity combinations are tested against the actual
    // proof helper in test_qdd.c; runtime must await its positive result.
    fixture();joints[0].holding=true;joints[0].config.stop_policy=QDD_STOP_HOLD;
    r=issue(HP_STOP,2,0);assert(r.phase==HP_ACCEPTED);
    supervise(fake_now);assert(host.active_id==2);
    stop_confirmation[0]=true;supervise(fake_now);assert(!host.active_id);
    r=issue(HP_STOP,2,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_OK);
    test_application_integration();
    printf("runtime %s: selection, telemetry, CAN fault ordering, lease/STOP and timing passed\n",APP_DIAGNOSTIC?"diagnostic":"production");
    return 0;
}


static void configured_game_fixture(void) {
    fixture();
    selected=COMPONENT_ALL;arm.selected=selected;
        arm.config.rocker_confirmed=true;arm.config.rocker_run_level=GPIO_PIN_SET;reset_inputs();stage=3;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    arm.config.sequence.confirmed=true;arm.config.sequence.clearance_mm=50;
    effector.driver_ready=true;
    reset_inputs();
}
static void sample_controls(unsigned count) {
    for(unsigned i=0;i<count;++i) {
        ++fake_now;
        app_inputs_sample_1ms();
    }
}
static void test_application_integration(void) {
    /* Production cannot dispatch a pick/place just because the drivers are
     * configured and an ARM lease exists; the operator lifecycle gates it. */
    configured_game_fixture();
    hp_reply_t r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
    update_game(fake_now);update_game(fake_now);
    assert(game.state==APP_GAME_DIFFICULTY&&!app_game_can_dispatch(&game));
#if !APP_DIAGNOSTIC
    r=issue(HP_PICK_PLACE_ORIENTED,3,0);
    assert(r.result==MOTION_UNHOMED&&!actuator_calls&&!host.active_id);
#endif
    r=issue(HP_GAME_CONTROL,4,HP_GAME_SELECT_DIFFICULTY|(3U<<8));
    assert(r.result==MOTION_OK&&game.difficulty==3);
    r=issue(HP_GAME_CONTROL,5,HP_GAME_CONFIRM);assert(r.result==MOTION_OK&&game.state==APP_GAME_READY);
    r=issue(HP_GAME_CONTROL,5,HP_GAME_CONFIRM);assert(game.state==APP_GAME_READY&&!actuator_calls);
    r=issue(HP_GAME_CONTROL,6,HP_GAME_START);assert(r.result==MOTION_OK&&game.state==APP_GAME_PLAYING);
    r=issue(HP_APP_STATUS,0,0);
    assert(r.value[0]==APP_GAME_PLAYING&&r.value[1]==3&&((unsigned)r.value[2]&31U)==31U);
    assert(isnan(r.value[4])&&isnan(r.value[5]));
    r=issue(HP_MOVE_LABELS,7,8U|(16U<<6));assert(r.result==MOTION_OK);
    r=issue(HP_APP_STATUS,0,0);assert(r.value[4]==8&&r.value[5]==16);
    r=issue(HP_PICK_PLACE_ORIENTED,8,0);
    assert(r.phase==HP_ACCEPTED&&game.state==APP_GAME_CHILD_BUSY&&actuator_calls==1);
    r=issue(HP_PICK_PLACE_ORIENTED,8,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==1);
    arm.sequence.result=MOTION_BUSY;supervise(fake_now);assert(host.active_id==8);
    arm.sequence.result=MOTION_OK;supervise(fake_now);
    assert(!host.active_id&&game.state==APP_GAME_PLAYING&&actuator_calls==1);
    r=issue(HP_PICK_PLACE_ORIENTED,8,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_OK);

    /* Pause cancels the child identity, waits for STOP proof, and cannot resume
     * until recovery and reference proofs are restored. Holding magnet stays. */
    r=issue(HP_PICK_PLACE_ORIENTED,9,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==2);
    joints[0].holding=true;effector.magnet_on=true;
    r=issue(HP_GAME_CONTROL,10,HP_GAME_PAUSE);
    assert(r.phase==HP_ACCEPTED&&local_stop_wait&&host.active_id==10&&!armed);
    assert(game.state==APP_GAME_PAUSED&&stop_calls==1&&effector.magnet_on);
    r=issue(HP_PICK_PLACE_ORIENTED,9,0);
    assert(r.phase==HP_COMPLETE&&r.result==MOTION_CANCELLED&&actuator_calls==2);
    arm.sequence.result=MOTION_OK;supervise(fake_now);
    assert(local_stop_wait&&host.active_id==10&&game.state==APP_GAME_PAUSED);
    r=issue(HP_GAME_CONTROL,11,HP_GAME_RESUME);assert(r.result==MOTION_BUSY);
    stop_confirmation[0]=true;joints[0].stop_pending=false;
    supervise(fake_now);assert(!local_stop_wait&&!host.active_id);
    r=issue(HP_GAME_CONTROL,10,HP_GAME_PAUSE);assert(r.phase==HP_COMPLETE&&r.result==MOTION_OK);
    r=issue(HP_RECOVER,12,0);assert(r.result==MOTION_OK);
    r=issue(HP_ARM,13,1000);assert(r.result==MOTION_OK);
    r=issue(HP_GAME_CONTROL,14,HP_GAME_RESUME);assert(r.result==MOTION_UNHOMED&&game.state==APP_GAME_PAUSED);
    effector.position_valid=rotation.position_valid=true;
    effector.result=rotation.result=MOTION_OK;
    r=issue(HP_GAME_CONTROL,15,HP_GAME_RESUME);
    assert(r.result==MOTION_OK&&game.state==APP_GAME_PLAYING&&actuator_calls==2&&effector.magnet_on);

    /* Rotation selection, Hall dependency, and a late health failure all use
     * the same dispatcher and supervision path as the other motion axes. */
    fixture();stage=2;selected=COMPONENT_HOST;arm.selected=selected;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    arm.config.sequence.confirmed=true;arm.config.sequence.clearance_mm=50;
    r=issue(HP_PREPARE_ROTATION,2,0);assert(r.result==MOTION_NOT_CONFIGURED&&!prepare_calls);
    selected|=COMPONENT_ROTATION;arm.selected=selected;
    r=issue(HP_PREPARE_ROTATION,3,0);assert(r.result==MOTION_OK&&prepare_calls==1);
    r=issue(HP_ARM,4,1000);assert(r.result==MOTION_OK);
    r=issue(HP_HOME_ROTATION,5,0);assert(r.result==MOTION_NOT_CONFIGURED&&!actuator_calls);
    selected|=COMPONENT_HALL_EF;arm.selected=selected;
    r=issue(HP_MOVE_ROTATION,6,0);assert(r.phase==HP_ACCEPTED&&actuator_calls==1);
    rotation_validation_result=MOTION_STALE;supervise(fake_now);
    assert(!armed&&!host.active_id&&arm.fault==MOTION_STALE&&stop_calls==1);
    r=issue(HP_MOVE_ROTATION,6,0);assert(r.phase==HP_COMPLETE&&r.result==MOTION_STALE);
    r=issue(HP_ARM,7,1000);assert(r.result==MOTION_STALE&&!armed);

    /* A confirmed software rocker inhibits ARM and stops existing authority.
     * The real 1 ms sampler and debounce produce the transition. */
    fixture();selected=COMPONENT_ROCKER|COMPONENT_HOST;arm.selected=selected;stage=2;
    arm.config.wiring_confirmed=arm.config.stop_plan_confirmed=true;
    arm.config.rocker_confirmed=true;arm.config.rocker_run_level=GPIO_PIN_SET;
    reset_inputs();arm.config.rocker_confirmed=false;
    r=issue(HP_ARM,2,1000);assert(r.result==MOTION_NOT_CONFIGURED&&!armed);
    arm.config.rocker_confirmed=true;
    r=issue(HP_ARM,3,1000);assert(r.result==MOTION_OK);
    fake_gpio[1].value&=~ROCKER_SWITCH_Pin;sample_controls(25);inputs(fake_now);
    assert(rocker_inhibits()&&!armed&&stop_calls==1);
    r=issue(HP_ARM,4,1000);assert(r.result==MOTION_UNHOMED&&!armed);

    /* A negative physical quadrature detent stays signed through PROBE. */
    fixture();selected=COMPONENT_ROTARY|COMPONENT_HOST;arm.selected=selected;reset_inputs();
    const uint8_t negative_ab[]={2,0,1,3};
    for(unsigned i=0;i<4;++i) {
        fake_gpio[1].value&=~(ROT_A_GPIO_Pin|ROT_B_GPIO_Pin);
        if(negative_ab[i]&2U)fake_gpio[1].value|=ROT_A_GPIO_Pin;
        if(negative_ab[i]&1U)fake_gpio[1].value|=ROT_B_GPIO_Pin;
        sample_controls(1);
    }
    inputs(fake_now);r=issue(HP_PROBE,2,0);
    assert(app_diagnostics.rotary_count==-1&&r.value[4]==-1.0f);

    /* Local stop is consumed before a FIFO command; simultaneous start/stop
     * buttons cannot turn a queued magnet request into an output change. */
    configured_game_fixture();r=issue(HP_ARM,2,1000);assert(r.result==MOTION_OK);
    make_game_playing();
    fake_gpio[1].value&=~(BUTTON1_Pin|BUTTON2_Pin);sample_controls(25);
    hp_command_t c={.opcode=HP_MAGNET,.session=10,.id=3,.boot_token=99,.arg=1};
    assert(hp_encode_command(&c,rx_packet));rx_pending=true;ready=true;
    last_tick_ms=fake_now;app_tick();
    assert(!rx_pending&&!armed&&!actuator_calls&&!effector.magnet_on&&stop_calls==1);
    assert(game.state==APP_GAME_PAUSED);
    assert((read_input_levels()&3U)==3U&&(input_selection&3U)==0); /* Absent planar Halls are never sampled. */
}
