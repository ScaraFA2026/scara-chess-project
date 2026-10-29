#include "scara_fsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
typedef struct {
    char events[64]; unsigned event_count, actions, fail_action, stops;
    motion_result_t preflight_result, status_result, failure_result;
    motion_result_t rotation_preflight_result;
    bool clearance, magnet_on;
    float z, q0, q1;
    float angle;
} fixture_t;
static void log_event(fixture_t *f,char event) {assert(f->event_count<sizeof(f->events)-1);f->events[f->event_count++]=event;}
static motion_result_t preflight(void *u,const float t[6],float c) {
    fixture_t *f=u;(void)t;(void)c;log_event(f,'P');return f->preflight_result;
}
static motion_result_t action(fixture_t *f,char event) {
    log_event(f,event);f->actions++;return f->actions==f->fail_action?f->failure_result:MOTION_OK;
}
static motion_result_t move_z(void *u,float z) {fixture_t *f=u;f->z=z;return action(f,'Z');}
static motion_result_t move_xy(void *u,float a,float b) {
    fixture_t*f=u;assert(f->clearance);f->q0=a;f->q1=b;return action(f,'X');
}
static motion_result_t status(void *u) {return ((fixture_t*)u)->status_result;}
static bool clearance(void *u,float z) {(void)z;return ((fixture_t*)u)->clearance;}
static motion_result_t magnet(void*u,bool on) {
    fixture_t*f=u;motion_result_t r=action(f,on?'+':'-');if(r==MOTION_OK)f->magnet_on=on;return r;
}
static void stop(void*u,motion_result_t why) {fixture_t*f=u;assert(why!=MOTION_OK);f->stops++;log_event(f,'!');}
static motion_result_t rotation_preflight(void *u,float pickup,float place) {
    fixture_t *f=u;assert(isfinite(pickup)&&isfinite(place));log_event(f,'V');return f->rotation_preflight_result;
}
static motion_result_t rotate(void *u,float angle) {
    fixture_t *f=u;assert(f->clearance);f->angle=angle;return action(f,'R');
}
static const sequence_ops_t ops={preflight,move_z,move_xy,status,clearance,magnet,stop,rotation_preflight,rotate};
static const sequence_config_t config={true,50,5,7,200};
static const float targets[6]={.1f,.2f,10,.3f,.4f,12};
static void setup(scara_sequence_t*s,fixture_t*f) {
    memset(f,0,sizeof(*f));f->clearance=true;f->failure_result=MOTION_COMM;sequence_init(s,&config,&ops,f);
    assert(!sequence_active(s)&&f->actions==0&&s->stage==SEQ_IDLE);
}
static uint32_t run_to_stage(scara_sequence_t*s,sequence_stage_t stage,uint32_t now) {
    for(unsigned i=0;i<150&&s->stage!=stage&&s->stage!=SEQ_FAULT;i++) sequence_tick(s,++now);
    assert(s->stage==stage);return now;
}
int main(void) {
    scara_sequence_t s;fixture_t f;setup(&s,&f);
    for(unsigned i=0;i<20;i++)assert(sequence_tick(&s,i)==MOTION_OK);
    assert(f.actions==0); /* Boot/idle ticking cannot activate hardware. */
    s.config.confirmed=false;assert(sequence_start(&s,targets,0)==MOTION_NOT_CONFIGURED&&f.actions==0);
    s.config=config;s.config.clearance_mm=NAN;assert(sequence_start(&s,targets,0)==MOTION_NOT_CONFIGURED);
    s.config=config;s.config.timeout_ms=0x80000000u;assert(sequence_start(&s,targets,0)==MOTION_NOT_CONFIGURED);
    s.config=config;s.config.pickup_dwell_ms=200;assert(sequence_start(&s,targets,0)==MOTION_NOT_CONFIGURED);
    s.config=config;s.config.pickup_dwell_ms=100;s.config.release_dwell_ms=100;
    assert(sequence_start(&s,targets,0)==MOTION_NOT_CONFIGURED&&f.actions==0);
    s.config=config;assert(sequence_start(&s,NULL,0)==MOTION_INVALID);
    float t[6];memcpy(t,targets,sizeof(t));
    for(unsigned i=0;i<6;i++){t[i]=NAN;assert(sequence_start(&s,t,0)==MOTION_INVALID);t[i]=targets[i];}
    t[2]=50;assert(sequence_start(&s,t,0)==MOTION_INVALID);
    t[2]=10;t[5]=INFINITY;assert(sequence_start(&s,t,0)==MOTION_INVALID);
    f.preflight_result=MOTION_UNHOMED;assert(sequence_start(&s,targets,0)==MOTION_UNHOMED&&f.actions==0);

    setup(&s,&f);assert(sequence_start(&s,targets,10)==MOTION_OK&&s.stage==SEQ_INITIAL_LIFT&&f.z==50);
    assert(sequence_start(&s,targets,10)==MOTION_BUSY);
    f.status_result=MOTION_BUSY;
    assert(sequence_tick(&s,11)==MOTION_BUSY&&s.stage==SEQ_INITIAL_LIFT&&f.actions==1);
    f.status_result=MOTION_OK;
    uint32_t now=run_to_stage(&s,SEQ_PICK_DWELL,11);
    assert(f.magnet_on&&f.z==10&&f.q0==targets[0]&&f.q1==targets[1]);
    unsigned actions=f.actions;
    assert(sequence_tick(&s,now+4)==MOTION_BUSY&&s.stage==SEQ_PICK_DWELL&&f.actions==actions);
    assert(sequence_tick(&s,now+5)==MOTION_BUSY&&s.stage==SEQ_CLEARANCE_LIFT&&f.z==50);
    now=run_to_stage(&s,SEQ_RELEASE_DWELL,now+5);
    assert(!f.magnet_on&&f.z==12&&f.q0==targets[3]&&f.q1==targets[4]);
    actions=f.actions;
    assert(sequence_tick(&s,now+6)==MOTION_BUSY&&s.stage==SEQ_RELEASE_DWELL&&f.actions==actions);
    assert(sequence_tick(&s,now+7)==MOTION_BUSY&&s.stage==SEQ_RETREAT&&f.z==50);
    assert(sequence_tick(&s,now+8)==MOTION_OK&&s.stage==SEQ_COMPLETE&&!sequence_active(&s));
    assert(strcmp(f.events,"PZXZ+ZXZ-Z")==0&&f.stops==0);
    assert(sequence_tick(&s,now+9)==MOTION_OK&&f.actions==9);

    for(unsigned failed=1;failed<=9;failed++) {
        setup(&s,&f);f.fail_action=failed;
        motion_result_t r=sequence_start(&s,targets,0);
        if(failed==1)assert(r==MOTION_COMM);
        for(unsigned i=1;i<100&&s.stage!=SEQ_FAULT;i++)sequence_tick(&s,i);
        assert(s.stage==SEQ_FAULT&&s.result==MOTION_COMM&&f.actions==failed&&f.stops==1);
        actions=f.actions;
        assert(sequence_start(&s,targets,101)==MOTION_COMM);
        assert(sequence_tick(&s,102)==MOTION_COMM&&f.actions==actions&&f.stops==1);
    }
    for(sequence_stage_t stage=SEQ_INITIAL_LIFT;stage<=SEQ_RETREAT;stage++) {
        setup(&s,&f);assert(sequence_start(&s,targets,0)==MOTION_OK);
        now=run_to_stage(&s,stage,0);actions=f.actions;bool held=f.magnet_on;
        f.status_result=MOTION_STALE;assert(sequence_tick(&s,now+1)==MOTION_STALE);
        assert(s.stage==SEQ_FAULT&&f.actions==actions&&f.stops==1&&held==f.magnet_on);
    }
    const sequence_stage_t gates[]={SEQ_INITIAL_LIFT,SEQ_CLEARANCE_LIFT,SEQ_RETREAT};
    for(unsigned i=0;i<3;i++) {
        setup(&s,&f);assert(sequence_start(&s,targets,0)==MOTION_OK);
        now=run_to_stage(&s,gates[i],0);actions=f.actions;f.clearance=false;
        assert(sequence_tick(&s,now+1)==MOTION_UNHOMED&&s.stage==SEQ_FAULT&&f.actions==actions&&f.stops==1);
    }
    setup(&s,&f);assert(sequence_start(&s,targets,UINT32_MAX-10)==MOTION_OK);
    f.status_result=MOTION_BUSY;
    assert(sequence_tick(&s,100)==MOTION_BUSY);
    assert(sequence_tick(&s,190)==MOTION_TIMEOUT&&s.stage==SEQ_FAULT&&f.stops==1);
    setup(&s,&f);assert(sequence_start(&s,targets,UINT32_MAX-10)==MOTION_OK);
    now=run_to_stage(&s,SEQ_COMPLETE,UINT32_MAX-10);assert(s.result==MOTION_OK&&f.stops==0);
    setup(&s,&f);assert(sequence_start(&s,targets,0)==MOTION_OK);
    now=run_to_stage(&s,SEQ_PICK_DWELL,0);assert(f.magnet_on);
    sequence_abort(&s,MOTION_DEVICE_FAULT);assert(s.stage==SEQ_FAULT&&f.magnet_on&&f.stops==1);
    for(unsigned failed=1;failed<=9;failed++) {
        setup(&s,&f);f.fail_action=failed;f.failure_result=MOTION_BUSY;
        motion_result_t r=sequence_start(&s,targets,0);
        if(failed==1)assert(r==MOTION_DEVICE_FAULT);
        for(unsigned i=1;i<100&&s.stage!=SEQ_FAULT;i++)sequence_tick(&s,i);
        assert(s.stage==SEQ_FAULT&&s.result==MOTION_DEVICE_FAULT&&f.stops==1);
        assert(sequence_tick(&s,101)==MOTION_DEVICE_FAULT);
    }
    /* An incomplete adapter cannot begin a sequence and cannot dereference a
     * missing callback. These failures cause no movement or magnet command. */
    for(unsigned missing=0;missing<7;missing++) {
        setup(&s,&f);
        switch(missing) {
        case 0:s.ops.preflight=NULL;break;case 1:s.ops.move_z=NULL;break;
        case 2:s.ops.move_xy=NULL;break;case 3:s.ops.status=NULL;break;
        case 4:s.ops.clearance=NULL;break;case 5:s.ops.magnet=NULL;break;
        default:s.ops.stop=NULL;break;
        }
        assert(sequence_start(&s,targets,0)==MOTION_NOT_CONFIGURED&&f.actions==0);
    }
    sequence_init(&s,NULL,NULL,NULL);assert(sequence_start(&s,targets,0)==MOTION_NOT_CONFIGURED);
    assert(!sequence_active(NULL)&&sequence_start(NULL,targets,0)==MOTION_INVALID);
    assert(sequence_tick(NULL,0)==MOTION_INVALID);sequence_abort(NULL,MOTION_TIMEOUT);
    setup(&s,&f);assert(sequence_start_oriented(&s,targets,15,-30,0)==MOTION_OK);
    now=run_to_stage(&s,SEQ_PICK_ROTATION,0);assert(sequence_active(&s)&&f.angle==15&&f.actions==2);
    f.status_result=MOTION_BUSY;actions=f.actions;
    assert(sequence_tick(&s,now+1)==MOTION_BUSY&&f.actions==actions&&s.stage==SEQ_PICK_ROTATION);
    f.status_result=MOTION_OK;now=run_to_stage(&s,SEQ_PLACE_ROTATION,now+1);
    assert(f.angle==-30&&f.magnet_on&&sequence_active(&s));
    now=run_to_stage(&s,SEQ_COMPLETE,now);assert(strcmp(f.events,"PVZRXZ+ZRXZ-Z")==0&&f.actions==11);
    assert(!sequence_active(&s)&&s.result==MOTION_OK&&!f.magnet_on);
    for(unsigned failed=1;failed<=11;failed++) {
        setup(&s,&f);f.fail_action=failed;
        motion_result_t r=sequence_start_oriented(&s,targets,15,-30,0);
        if(failed==1)assert(r==MOTION_COMM);
        for(unsigned i=1;i<100&&s.stage!=SEQ_FAULT;i++)sequence_tick(&s,i);
        assert(s.stage==SEQ_FAULT&&s.result==MOTION_COMM&&f.actions==failed&&f.stops==1);
        sequence_abort(&s,MOTION_CANCELLED);assert(s.result==MOTION_COMM);
    }
    const sequence_stage_t rotation_gates[]={SEQ_PICK_ROTATION,SEQ_PLACE_ROTATION};
    for(unsigned i=0;i<2;i++) {
        setup(&s,&f);assert(sequence_start_oriented(&s,targets,15,-30,0)==MOTION_OK);
        now=run_to_stage(&s,rotation_gates[i],0);actions=f.actions;bool held=f.magnet_on;
        f.clearance=false;assert(sequence_tick(&s,now+1)==MOTION_UNHOMED&&f.actions==actions&&f.magnet_on==held);
        setup(&s,&f);assert(sequence_start_oriented(&s,targets,15,-30,0)==MOTION_OK);
        now=run_to_stage(&s,rotation_gates[i],0);actions=f.actions;held=f.magnet_on;
        f.status_result=MOTION_STALE;assert(sequence_tick(&s,now+1)==MOTION_STALE&&f.actions==actions&&f.magnet_on==held);
        setup(&s,&f);assert(sequence_start_oriented(&s,targets,15,-30,0)==MOTION_OK);
        now=run_to_stage(&s,rotation_gates[i],0);actions=f.actions;held=f.magnet_on;
        sequence_abort(&s,MOTION_CANCELLED);assert(!sequence_active(&s)&&s.result==MOTION_CANCELLED&&f.actions==actions&&f.magnet_on==held);
    }
    setup(&s,&f);f.rotation_preflight_result=MOTION_INVALID;
    assert(sequence_start_oriented(&s,targets,15,-30,0)==MOTION_INVALID&&f.actions==0&&s.stage==SEQ_IDLE);
    setup(&s,&f);s.ops.rotation_preflight=NULL;
    assert(sequence_start_oriented(&s,targets,15,-30,0)==MOTION_NOT_CONFIGURED&&f.actions==0);
    setup(&s,&f);s.ops.move_rotation=NULL;
    assert(sequence_start_oriented(&s,targets,15,-30,0)==MOTION_NOT_CONFIGURED&&f.actions==0);
    assert(sequence_start(&s,targets,0)==MOTION_OK); /* Legacy sequence has no rotation requirement. */
    setup(&s,&f);assert(sequence_start_oriented(&s,targets,NAN,-30,0)==MOTION_INVALID&&f.actions==0);
    setup(&s,&f);assert(sequence_start_oriented(&s,targets,15,INFINITY,0)==MOTION_INVALID&&f.actions==0);
    puts("Sequence tests passed: ordered stages, clearance gates, every command/status failure, dwell/deadline wrap, no boot actuation");
}
