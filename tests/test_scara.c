/* Actual arm orchestration with test-only subsystem adapters. */
#include "runtime_stubs/stm32g4xx_hal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define CS_J0_ENCODER_Pin 4096U
#define CS_J1_ENCODER_Pin 8192U
#define J0_HALL_GPIO_Port GPIOA
#define J1_HALL_GPIO_Port GPIOC
#include "../mcu_src/scara_chess_embedded/Core/Src/scara.c"

GPIO_TypeDef fake_gpio[3];TIM_TypeDef fake_tim;
FDCAN_HandleTypeDef hfdcan1;SPI_HandleTypeDef hspi2,hspi3;TIM_HandleTypeDef htim1={&fake_tim},htim3={&fake_tim};
static QDDJoint_t joints[2];static moteus_motor_t motors[2];static EndEffector_t effector;
static RotationAxis_t rotor;
static uint32_t now=100;
static unsigned preflight_calls,starts[2],stops[2],z_starts,z_stops,magnet_calls,steps_calls;
static unsigned sensor_samples,driver_services,driver_probes,fast_ticks;
static unsigned rotation_starts,rotation_stops,rotation_services,rotation_probes,rotation_fast_ticks,rotation_recovers;
static motion_result_t rotation_start_result,rotation_recover_result,rotation_validation;
static unsigned feedback_updates[2];
static unsigned allocations,configure_calls[2];
static uint32_t sample_delay_ms;
static motion_result_t preflight_result[2],start_result[2],status_result[2];
static bool sample_valid=true;
uint32_t HAL_GetTick(void){return now;}
static unsigned index_of(const QDDJoint_t*j){assert(j==&joints[0]||j==&joints[1]);return j==&joints[1];}
QDDJoint_t*qdd_joint_init(FDCAN_HandleTypeDef*b,uint32_t id,GPIO_TypeDef*e,uint16_t ep,GPIO_TypeDef*h,uint16_t hp,uint8_t ratio){(void)b;(void)e;(void)ep;(void)h;(void)hp;(void)ratio;allocations++;if(!id||id>2)return NULL;QDDJoint_t*j=&joints[id-1];memset(j,0,sizeof(*j));j->allocated=true;j->motor=&motors[id-1];return j;}
motion_result_t qdd_configure(QDDJoint_t*j,const qdd_config_t*c){configure_calls[index_of(j)]++;j->config=*c;j->configured=c->confirmed;return c->confirmed?MOTION_OK:MOTION_NOT_CONFIGURED;}
motion_result_t qdd_preflight(const QDDJoint_t*j,float rad,uint32_t ms){(void)ms;preflight_calls++;return isfinite(rad)?preflight_result[index_of(j)]:MOTION_INVALID;}
motion_result_t qdd_start(QDDJoint_t*j,float rad,uint32_t ms){(void)rad;(void)ms;unsigned i=index_of(j);assert(preflight_calls>=2);starts[i]++;if(start_result[i]!=MOTION_OK)return start_result[i];j->is_busy=true;j->holding=true;return MOTION_OK;}
motion_result_t qdd_stop(QDDJoint_t*j,uint32_t ms){(void)ms;stops[index_of(j)]++;j->is_busy=false;j->holding=false;return MOTION_OK;}
motion_result_t qdd_status(const QDDJoint_t*j,uint32_t ms){(void)ms;return status_result[index_of(j)];}
motion_result_t qdd_validate_active(const QDDJoint_t*j,uint32_t ms){(void)ms;return status_result[index_of(j)];}
motion_result_t qdd_recover(QDDJoint_t*j,uint32_t ms){(void)ms;j->calibrated=false;return status_result[index_of(j)];}
uint32_t qdd_feedback_age(const QDDJoint_t*j,uint32_t ms){return j&&j->seen_feedback?ms-j->last_feedback_ms:UINT32_MAX;}
void qdd_set_reference_valid(QDDJoint_t*j,bool valid){j->calibrated=valid&&j->configured&&j->output_valid;}
/* Adapter models QDD's velocity contract: an update at an identical timestamp
 * cannot produce a velocity. Scheduler tests verify when this API is called. */
void qdd_set_output_feedback(QDDJoint_t*j,float r,uint32_t ms,bool valid){
    feedback_updates[index_of(j)]++;
    if(!valid||!isfinite(r)){j->output_valid=false;return;}
    j->output_velocity_rad_s=j->output_valid&&ms!=j->output_ms?
        (r-j->output_rad)*1000.0f/(float)(ms-j->output_ms):NAN;
    j->output_rad=r;j->output_ms=ms;j->output_valid=true;j->output_sequence++;
}
void qdd_tick(QDDJoint_t*j,uint32_t ms){(void)j;(void)ms;}
EndEffector_t*end_effector_init(SPI_HandleTypeDef*s,TIM_HandleTypeDef*t,uint32_t c){(void)s;(void)t;(void)c;return &effector;}
motion_result_t end_effector_configure(EndEffector_t*e,const ef_config_t*c){e->config=*c;e->configured=c->valid;return c->valid?MOTION_OK:MOTION_NOT_CONFIGURED;}
motion_result_t end_effector_configure_magnet(EndEffector_t*e,bool valid,GPIO_PinState p){(void)p;e->magnet_configured=valid;return valid?MOTION_OK:MOTION_NOT_CONFIGURED;}
bool ef_distance_to_steps(float d,float scale,uint32_t*p){steps_calls++;double n=fabs((double)d)*scale;if(!isfinite(n)||scale<=0||n>65536)return false;*p=(uint32_t)floor(n+.5);return true;}
motion_result_t end_effector_preflight(const EndEffector_t *e, float z) {
    if (!e->configured)
        return MOTION_NOT_CONFIGURED;
    if (!e->position_valid)
        return MOTION_UNHOMED;
    steps_calls++;
    ef_z_plan_t plan;
    return ef_plan_z(&e->config,e->position_steps,z,&plan);
}
motion_result_t end_effector_start_z(EndEffector_t*e,float z,uint32_t ms){(void)e;(void)z;(void)ms;z_starts++;return MOTION_OK;}
motion_result_t end_effector_stop(EndEffector_t*e,motion_result_t r){z_stops++;e->position_valid=false;e->result=r;return r;}
motion_result_t end_effector_recover(EndEffector_t*e){e->position_valid=false;return MOTION_OK;}
motion_result_t end_effector_tick(EndEffector_t*e,uint32_t ms){(void)ms;fast_ticks++;return e->result;}
motion_result_t end_effector_service_driver(EndEffector_t*e,uint32_t ms){driver_services++;e->last_driver_check_ms=ms;return e->result;}
motion_result_t end_effector_probe(EndEffector_t*e){(void)e;driver_probes++;return MOTION_OK;}
motion_result_t end_effector_validate_active(const EndEffector_t*e,uint32_t ms){
    if(e->result!=MOTION_OK&&e->result!=MOTION_BUSY&&e->result!=MOTION_UNHOMED&&e->result!=MOTION_CANCELLED)return e->result;
    return e->enabled&&ms-e->last_driver_check_ms>EF_DRIVER_MAX_AGE_MS?MOTION_STALE:MOTION_OK;
}
motion_result_t end_effector_set_magnet(EndEffector_t*e,bool on){magnet_calls++;e->magnet_on=on;return MOTION_OK;}
RotationAxis_t*rotation_init(SPI_HandleTypeDef*b,TIM_HandleTypeDef*t,uint32_t c){assert(b==&hspi3&&t==&htim3&&c==TIM_CHANNEL_2);return &rotor;}
motion_result_t rotation_configure(RotationAxis_t*r,const rotation_config_t*c){r->config=*c;r->configured=c->valid;return c->valid?MOTION_OK:MOTION_NOT_CONFIGURED;}
motion_result_t rotation_validate_active(const RotationAxis_t*r,uint32_t ms){
    if(rotation_validation!=MOTION_OK)return rotation_validation;
    return r->enabled&&ms-r->last_driver_check_ms>ROTATION_DRIVER_MAX_AGE_MS?MOTION_STALE:MOTION_OK;
}
motion_result_t rotation_preflight(const RotationAxis_t*r,float deg){
    if(!r||!r->configured||!r->driver_ready)return MOTION_NOT_CONFIGURED;
    if(!r->position_valid)return MOTION_UNHOMED;
    if(r->result!=MOTION_OK)return r->result;
    rotation_plan_t p;return rotation_plan(&r->config,r->position_steps,deg,&p);
}
motion_result_t rotation_start(RotationAxis_t*r,float deg,uint32_t ms){
    (void)ms;rotation_starts++;
    if(rotation_start_result!=MOTION_OK)return rotation_start_result;
    motion_result_t v=rotation_preflight(r,deg);if(v!=MOTION_OK)return v;
    r->phase=ROTATION_MOVING;r->result=MOTION_BUSY;r->enabled=true;return MOTION_OK;
}
motion_result_t rotation_stop(RotationAxis_t*r,motion_result_t why){rotation_stops++;r->phase=ROTATION_IDLE;r->result=why;r->position_valid=false;return why;}
motion_result_t rotation_recover(RotationAxis_t*r){rotation_recovers++;if(rotation_recover_result!=MOTION_OK)return rotation_recover_result;r->position_valid=false;r->result=MOTION_UNHOMED;return MOTION_OK;}
motion_result_t rotation_tick(RotationAxis_t*r,uint32_t ms){(void)ms;rotation_fast_ticks++;return r->result;}
motion_result_t rotation_service_driver(RotationAxis_t*r,uint32_t ms){rotation_services++;r->last_driver_check_ms=ms;return r->result;}
motion_result_t rotation_probe(RotationAxis_t*r){(void)r;rotation_probes++;return MOTION_OK;}
void as5048a_init(as5048a_t*s,SPI_HandleTypeDef*b,GPIO_TypeDef*p,uint16_t pin){memset(s,0,sizeof(*s));s->bus=b;s->cs_port=p;s->cs_pin=pin;}
motion_result_t as5048a_configure(as5048a_t*s,const as5048a_calibration_t*c){s->calibration=*c;return c->valid?MOTION_OK:MOTION_NOT_CONFIGURED;}
motion_result_t as5048a_sample(as5048a_t*s,uint32_t ms){sensor_samples++;now+=sample_delay_ms;s->valid=s->mapped_valid=sample_valid;s->joint_rev=sample_valid?.125f:NAN;if(sample_valid)s->sample_ms=ms;return sample_valid?MOTION_OK:MOTION_COMM;}
static void fixture(Scara_t*s){
    memset(s,0,sizeof(*s));memset(joints,0,sizeof(joints));memset(motors,0,sizeof(motors));memset(&effector,0,sizeof(effector));
    memset(&rotor,0,sizeof(rotor));
    memset(starts,0,sizeof(starts));memset(stops,0,sizeof(stops));memset(preflight_result,0,sizeof(preflight_result));
    memset(start_result,0,sizeof(start_result));memset(status_result,0,sizeof(status_result));
    preflight_calls=z_starts=z_stops=magnet_calls=steps_calls=0;sample_valid=true;now=100;
    sensor_samples=driver_services=driver_probes=fast_ticks=0;
    rotation_starts=rotation_stops=rotation_services=rotation_probes=rotation_fast_ticks=rotation_recovers=0;
    rotation_start_result=rotation_recover_result=rotation_validation=MOTION_OK;
    memset(feedback_updates,0,sizeof(feedback_updates));memset(configure_calls,0,sizeof(configure_calls));sample_delay_ms=0;allocations=0;
    s->selected=COMPONENT_ARM;s->config.sequence=(sequence_config_t){true,50,1,1,1000000};
    s->ef=&effector;effector.configured=effector.driver_ready=effector.position_valid=effector.enabled=true;
    effector.magnet_configured=true;effector.absolute_height=50;effector.position_steps=50000;effector.result=MOTION_OK;
    effector.last_driver_check_ms=now;
    effector.config=(ef_config_t){.valid=true,.homing_valid=true,.home_mm=0,.steps_per_mm=1000,.min_mm=0,.max_mm=100,.timer_tick_hz=1000000,.pulse_hz=1000,.move_timeout_ms=200000};
    s->rotation=&rotor;rotor.configured=rotor.driver_ready=rotor.position_valid=true;rotor.last_driver_check_ms=now;
    rotor.config=(rotation_config_t){.valid=true,.homing_valid=true,.home_deg=0,.steps_per_degree=1,.min_deg=-100000,.max_deg=100000,.timer_tick_hz=1000000,.pulse_hz=1000,.move_timeout_ms=200000};
    for(unsigned i=0;i<2;i++){
        s->joint[i]=&joints[i];joints[i].motor=&motors[i];joints[i].configured=true;joints[i].output_valid=true;
        joints[i].seen_feedback=true;joints[i].last_feedback_ms=now;joints[i].output_ms=now;
        joints[i].config.feedback_timeout_ms=20;joints[i].config.velocity_tolerance_rad_s=.01f;
        s->encoder[i].mapped_valid=true;s->encoder[i].sample_ms=now;
        motors[i].result.mode=MOTEUS_MODE_STOPPED;
    }
    sequence_ops_t o={seq_preflight,seq_z,seq_xy,seq_status,seq_clearance,seq_magnet,seq_stop,seq_rotation_preflight,seq_rotation};
    sequence_init(&s->sequence,&s->config.sequence,&o,s);
}
static void run_tick(Scara_t*s){
    unsigned jobs=sensor_samples+driver_services+driver_probes+rotation_services+rotation_probes;
    scara_tick(s,now);
    assert(sensor_samples+driver_services+driver_probes+rotation_services+rotation_probes-jobs<=1);
}
int main(void){
    Scara_t s;fixture(&s);
    board_config_t unset={0};scara_init(&s,&unset);
    assert(!s.joint[0]&&!s.joint[1]&&z_starts==0&&magnet_calls==0);
    fixture(&s);unset.motor_id[0]=BOARD_RESERVED_MOTEUS_ID;unset.motor_id[1]=2;scara_init(&s,&unset);
    assert(!s.joint[0]&&s.joint[1]==&joints[1]&&allocations==1&&s.fault==MOTION_OK);
    fixture(&s);unset.motor_id[0]=1;unset.motor_id[1]=BOARD_RESERVED_MOTEUS_ID;scara_init(&s,&unset);
    assert(s.joint[0]==&joints[0]&&!s.joint[1]&&allocations==1&&s.fault==MOTION_OK);
    /* Integrated encoder scheduling makes deadlines <=5ms impossible even
     * though reusable standalone QDD may support a faster feedback provider. */
    for(unsigned axis=0;axis<2;axis++)for(uint32_t timeout=0;timeout<=SCARA_ENCODER_POLL_MS;timeout++) {
        fixture(&s);board_config_t timing={.wiring_confirmed=true,.stop_plan_confirmed=true};
        for(unsigned i=0;i<2;i++) {
            timing.motor_id[i]=(uint8_t)(i+1);timing.joint[i].confirmed=true;
            timing.joint[i].feedback_timeout_ms=i==axis?timeout:20;
        }
        scara_init(&s,&timing);
        assert(s.joint[axis]&&!s.joint[axis]->configured&&configure_calls[axis]==0);
        assert(s.joint[axis^1]->configured&&configure_calls[axis^1]==1);
        assert(s.fault==MOTION_OK&&allocations==2&&starts[0]==0&&starts[1]==0&&z_starts==0&&magnet_calls==0);
    }
    fixture(&s);board_config_t timing={.wiring_confirmed=true,.stop_plan_confirmed=true};
    timing.motor_id[0]=1;timing.joint[0].confirmed=true;
    timing.joint[0].feedback_timeout_ms=SCARA_ENCODER_POLL_MS+1;
    scara_init(&s,&timing);assert(s.joint[0]->configured&&configure_calls[0]==1);
    /* Passing the necessary scheduling floor must not bypass either signoff. */
    for(unsigned missing=0;missing<2;missing++) {
        fixture(&s);timing.wiring_confirmed=missing!=0;timing.stop_plan_confirmed=missing!=1;
        scara_init(&s,&timing);assert(!s.joint[0]->configured&&configure_calls[0]==0);
    }
    fixture(&s);s.selected&=~(COMPONENT_MAGNET|COMPONENT_HALL2);effector.magnet_configured=false;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_OK&&starts[0]==1&&starts[1]==1&&preflight_calls==2);
    fixture(&s);preflight_result[1]=MOTION_INVALID;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_INVALID&&starts[0]==0&&starts[1]==0);
    fixture(&s);start_result[1]=MOTION_COMM;effector.magnet_on=true;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_COMM&&starts[0]==1&&starts[1]==1&&stops[0]==1&&z_stops==1);
    assert(s.fault==MOTION_COMM&&!effector.position_valid&&effector.magnet_on&&magnet_calls==0);
    fixture(&s);start_result[0]=MOTION_COMM;joints[1].holding=true;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_COMM&&starts[1]==0&&stops[1]==1&&s.fault==MOTION_COMM);
    fixture(&s);effector.absolute_height=50;effector.position_steps=49999;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_UNHOMED&&starts[0]==0);
    fixture(&s);effector.position_valid=false;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_UNHOMED&&starts[0]==0);
    fixture(&s);effector.last_driver_check_ms=now-EF_DRIVER_MAX_AGE_MS-1;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_UNHOMED&&starts[0]==0);
    fixture(&s);effector.driver_ready=false;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_UNHOMED&&starts[0]==0);
    fixture(&s);effector.absolute_height=INFINITY;effector.position_steps=INT64_MAX;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_UNHOMED&&starts[0]==0);
    fixture(&s);effector.absolute_height=-INFINITY;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_OK&&starts[0]==1&&starts[1]==1);
    /* 1/3 rounds upward in telemetry. Canonical one-step position has not
     * reached that rounded float clearance and must not authorize XY. */
    fixture(&s);effector.config.steps_per_mm=3;effector.position_steps=1;
    effector.absolute_height=1.0f/3;s.config.sequence.clearance_mm=1.0f/3;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_UNHOMED&&starts[0]==0);
    fixture(&s);s.selected&=~COMPONENT_ENCODER1;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_NOT_CONFIGURED&&starts[0]==0);
    fixture(&s);s.fault=MOTION_STALE;
    assert(scara_move_xy(&s,.1f,.2f,now)==MOTION_STALE&&starts[0]==0);

    const float targets[6]={0,0,0,.1f,.2f,0};
    fixture(&s);effector.config.steps_per_mm=3;effector.position_steps=1;
    effector.absolute_height=1.0f/3;s.sequence.config.clearance_mm=1.0f/3;
    assert(sequence_start(&s.sequence,targets,now)==MOTION_INVALID&&z_starts==0&&starts[0]==0);
    fixture(&s);s.sequence.config.clearance_mm=100;
    /* All current->target pulses fit; future 100->0 needs 100000 and must be rejected before first Z command. */
    assert(sequence_start(&s.sequence,targets,now)==MOTION_INVALID&&z_starts==0&&starts[0]==0&&steps_calls==3);
    fixture(&s);s.sequence.config.clearance_mm=100;effector.config.steps_per_mm=1;effector.position_steps=50;
    effector.config.pulse_hz=1;effector.config.move_timeout_ms=75000;
    assert(sequence_start(&s.sequence,targets,now)==MOTION_INVALID&&z_starts==0);
    fixture(&s);s.sequence.config.clearance_mm=50.4f;effector.config.steps_per_mm=1;effector.position_steps=50;
    assert(sequence_start(&s.sequence,targets,now)==MOTION_INVALID&&z_starts==0);
    fixture(&s);assert(sequence_start(&s.sequence,targets,now)==MOTION_OK&&z_starts==1&&starts[0]==0);

    fixture(&s);assert(scara_reference(&s,0,now)==MOTION_OK&&joints[0].calibrated);
    fixture(&s);joints[0].seen_feedback=false;assert(scara_reference(&s,0,now)==MOTION_STALE&&!joints[0].calibrated);
    fixture(&s);joints[0].last_feedback_ms=now-20;assert(scara_reference(&s,0,now)==MOTION_STALE);
    fixture(&s);s.encoder[0].sample_ms=now-21;assert(scara_reference(&s,0,now)==MOTION_STALE);
    fixture(&s);s.encoder[0].mapped_valid=false;assert(scara_reference(&s,0,now)==MOTION_UNHOMED);
    fixture(&s);motors[0].result.fault=1;assert(scara_reference(&s,0,now)==MOTION_DEVICE_FAULT);
    fixture(&s);motors[0].result.mode=MOTEUS_MODE_POSITION;assert(scara_reference(&s,0,now)==MOTION_DEVICE_FAULT);
    fixture(&s);joints[0].output_velocity_rad_s=NAN;assert(scara_reference(&s,0,now)==MOTION_BUSY);
    fixture(&s);joints[0].output_velocity_rad_s=.1f;assert(scara_reference(&s,0,now)==MOTION_BUSY);
    fixture(&s);status_result[0]=MOTION_DEVICE_FAULT;
    assert(scara_reference(&s,0,now)==MOTION_DEVICE_FAULT&&!joints[0].calibrated);
    fixture(&s);s.selected&=~COMPONENT_QDD0;assert(scara_reference(&s,0,now)==MOTION_UNHOMED);
    fixture(&s);effector.last_driver_check_ms=now-EF_DRIVER_POLL_MS;sample_valid=false;run_tick(&s);
    assert(!joints[0].output_valid&&joints[1].output_valid&&sensor_samples==1&&driver_services==0);
    run_tick(&s);
    assert(!joints[0].output_valid&&!joints[1].output_valid);
    assert(sensor_samples==2&&driver_services==0);
    run_tick(&s);
    assert(sensor_samples==2&&driver_services==1&&fast_ticks==3&&driver_probes==0);
    fixture(&s);effector.driver_ready=false;
    for(unsigned i=0;i<3;i++)run_tick(&s);
    assert(sensor_samples==2&&driver_probes==1&&driver_services==0&&!effector.driver_ready);
    now=199;for(unsigned i=0;i<3;i++)run_tick(&s);
    assert(driver_probes==1);
    now=200;for(unsigned i=0;i<3;i++)run_tick(&s);
    assert(driver_probes==2&&driver_services==0&&!effector.driver_ready);
    fixture(&s);s.selected=COMPONENT_ENCODER0;run_tick(&s);
    assert(joints[0].output_valid&&fabsf(joints[0].output_rad-.125f*TAU)<1e-6f);
    run_tick(&s);run_tick(&s);
    assert(joints[1].output_rad==0&&sensor_samples==1&&driver_services==0&&driver_probes==0&&fast_ticks==0);

    /* Fast round-robin loops must preserve a usable velocity until a new,
     * separately timed sample arrives. Each axis has an independent deadline. */
    fixture(&s);effector.last_driver_check_ms=now-EF_DRIVER_POLL_MS;
    for(unsigned i=0;i<20;i++)run_tick(&s);
    assert(sensor_samples==2&&driver_services==1&&feedback_updates[0]==1&&feedback_updates[1]==1);
    now=104;for(unsigned i=0;i<20;i++)run_tick(&s);
    assert(sensor_samples==2&&driver_services==1);
    now=105;run_tick(&s);
    assert(feedback_updates[0]+feedback_updates[1]==3);
    run_tick(&s);
    assert(feedback_updates[0]==2&&feedback_updates[1]==2);
    assert(joints[0].output_ms==105&&joints[1].output_ms==105);
    assert(joints[0].output_velocity_rad_s==0&&joints[1].output_velocity_rad_s==0);
    for(unsigned i=0;i<20;i++)run_tick(&s);
    assert(sensor_samples==4&&driver_services==1);
    assert(joints[0].output_velocity_rad_s==0&&joints[1].output_velocity_rad_s==0);
    assert(scara_reference(&s,0,now)==MOTION_OK&&scara_reference(&s,1,now)==MOTION_OK);

    /* Publish after transfer completion and rate-limit both good and failed
     * attempts. A failed attempt must not refresh the last valid sample time. */
    fixture(&s);s.selected=COMPONENT_ENCODER0;sample_delay_ms=2;run_tick(&s);
    assert(now==102&&s.last_encoder_attempt_ms[0]==102&&s.encoder[0].sample_ms==102&&joints[0].output_ms==102);
    now=106;run_tick(&s);assert(sensor_samples==1);
    now=107;run_tick(&s);assert(sensor_samples==2&&now==109&&joints[0].output_ms==109);
    assert(joints[0].output_velocity_rad_s==0);
    fixture(&s);s.selected=COMPONENT_ENCODER0;sample_valid=false;sample_delay_ms=2;run_tick(&s);
    assert(s.last_encoder_attempt_ms[0]==102&&s.encoder[0].sample_ms==100&&!joints[0].output_valid);
    now=106;run_tick(&s);assert(sensor_samples==1);
    now=107;run_tick(&s);assert(sensor_samples==2&&s.encoder[0].sample_ms==100);
    fixture(&s);s.selected=COMPONENT_ENCODER0;now=UINT32_MAX-2U;run_tick(&s);
    now=1;run_tick(&s);assert(sensor_samples==1);
    now=2;run_tick(&s);assert(sensor_samples==2);
    /* A failed TX can leave ownership without any active motion flags. */
    for(unsigned axis=0;axis<2;++axis){
        fixture(&s);joints[axis].stop_required=true;
        assert(!joints[axis].holding&&!joints[axis].is_busy&&!joints[axis].stop_pending);
        assert(scara_reference(&s,axis,now)==MOTION_BUSY);
        scara_stop(&s,MOTION_COMM);
        assert(stops[axis]==1&&stops[1-axis]==0&&s.fault==MOTION_COMM);
    }
    /* Oriented sequences preflight both future pulse segments before Z moves. */
    fixture(&s);
    assert(sequence_start_oriented(&s.sequence,targets,15,-30,now)==MOTION_NOT_CONFIGURED&&z_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION;
    assert(sequence_start_oriented(&s.sequence,targets,15,-30,now)==MOTION_NOT_CONFIGURED&&z_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION|COMPONENT_HALL_EF;rotor.position_valid=false;
    assert(sequence_start_oriented(&s.sequence,targets,15,-30,now)==MOTION_UNHOMED&&z_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION|COMPONENT_HALL_EF;rotor.driver_ready=false;
    assert(sequence_start_oriented(&s.sequence,targets,15,-30,now)==MOTION_NOT_CONFIGURED&&z_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION|COMPONENT_HALL_EF;rotor.last_driver_check_ms=now-41;
    assert(sequence_start_oriented(&s.sequence,targets,15,-30,now)==MOTION_STALE&&z_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION|COMPONENT_HALL_EF;
    assert(sequence_start_oriented(&s.sequence,targets,-40000,40000,now)==MOTION_INVALID&&z_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION|COMPONENT_HALL_EF;
    assert(sequence_start_oriented(&s.sequence,targets,15,-30,now)==MOTION_OK&&z_starts==1);
    assert(sequence_tick(&s.sequence,now)==MOTION_BUSY&&s.sequence.stage==SEQ_PICK_ROTATION&&rotation_starts==1);
    assert(sequence_tick(&s.sequence,now)==MOTION_BUSY&&starts[0]==0&&starts[1]==0);
    rotor.result=MOTION_OK;rotor.phase=ROTATION_IDLE;
    assert(sequence_tick(&s.sequence,now)==MOTION_BUSY&&s.sequence.stage==SEQ_APPROACH&&starts[0]==1&&starts[1]==1);
    rotation_validation=MOTION_COMM;effector.magnet_on=true;
    assert(sequence_tick(&s.sequence,now)==MOTION_COMM&&s.sequence.stage==SEQ_FAULT);
    assert(rotation_stops==1&&z_stops==1&&stops[0]==1&&stops[1]==1&&effector.magnet_on);
    scara_stop(&s,MOTION_CANCELLED);assert(s.fault==MOTION_COMM&&effector.magnet_on);
    /* A never-enabled, uncalibrated rotation cannot break the legacy sequence. */
    fixture(&s);s.selected|=COMPONENT_ROTATION;rotor.configured=rotor.driver_ready=rotor.position_valid=false;rotor.result=MOTION_NOT_CONFIGURED;
    assert(sequence_start(&s.sequence,targets,now)==MOTION_OK);
    assert(sequence_tick(&s.sequence,now)==MOTION_BUSY&&s.sequence.stage==SEQ_APPROACH&&rotation_starts==0);
    /* Coordinated rotation is authorized only at established Z clearance. */
    fixture(&s);assert(scara_move_rotation(&s,15,now)==MOTION_NOT_CONFIGURED&&rotation_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION;effector.position_steps=49999;
    assert(scara_move_rotation(&s,15,now)==MOTION_UNHOMED&&rotation_starts==0);
    fixture(&s);s.selected|=COMPONENT_ROTATION;rotation_start_result=MOTION_COMM;effector.magnet_on=true;rotor.enabled=true;
    assert(scara_move_rotation(&s,15,now)==MOTION_COMM&&s.fault==MOTION_COMM&&z_stops==1&&rotation_stops==1&&effector.magnet_on);
    fixture(&s);s.selected|=COMPONENT_ROTATION;rotor.enabled=true;effector.magnet_on=true;
    scara_stop(&s,MOTION_CANCELLED);
    assert(s.fault==MOTION_CANCELLED&&rotation_stops==1&&rotor.enabled&&!rotor.position_valid&&effector.magnet_on);
    rotation_recover_result=MOTION_DEVICE_FAULT;
    assert(scara_recover(&s,now)==MOTION_DEVICE_FAULT&&s.fault==MOTION_CANCELLED);
    rotation_recover_result=MOTION_OK;
    assert(scara_recover(&s,now)==MOTION_OK&&rotation_recovers==2&&s.fault==MOTION_OK&&!rotor.position_valid&&rotor.enabled);
    /* Four SPI participants still consume at most one transaction job/tick. */
    fixture(&s);s.selected|=COMPONENT_ROTATION;effector.last_driver_check_ms=rotor.last_driver_check_ms=now-20;
    for(unsigned i=0;i<4;i++)run_tick(&s);
    assert(sensor_samples==2&&driver_services==1&&rotation_services==1&&rotation_fast_ticks==4&&fast_ticks==4);
    fixture(&s);s.selected=COMPONENT_ROTATION;rotor.driver_ready=false;
    run_tick(&s);assert(rotation_probes==1&&s.rotation_probe_result==MOTION_OK);
    now=199;run_tick(&s);assert(rotation_probes==1);
    now=200;run_tick(&s);assert(rotation_probes==2&&sensor_samples==0&&driver_services==0);
    for(unsigned source=0;source<3;source++) {
        fixture(&s);s.selected|=COMPONENT_ROTATION;rotor.enabled=true;
        s.sequence.stage=SEQ_PICK_ROTATION;s.sequence.result=MOTION_BUSY;effector.magnet_on=true;
        if(source==0)status_result[0]=MOTION_DEVICE_FAULT;
        else if(source==1)effector.result=MOTION_DEVICE_FAULT;
        else rotation_validation=MOTION_DEVICE_FAULT;
        sequence_abort(&s.sequence,MOTION_CANCELLED);
        assert(s.fault==MOTION_DEVICE_FAULT&&s.sequence.result==MOTION_DEVICE_FAULT&&effector.magnet_on);
        assert(rotation_stops==1&&z_stops==1);
    }
    puts("SCARA orchestration tests passed: preflight/partial failures, XY dependencies, future Z path, healthy reference and bounded SPI scheduling");
}
