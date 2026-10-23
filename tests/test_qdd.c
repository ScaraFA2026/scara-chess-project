/* Test-only transport and clock. No stubs are linked into target firmware. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <float.h>
#include "qdd_joint.h"
static uint32_t ticks, transmissions;
static HAL_StatusTypeDef tx_result;
static moteus_can_frame_t last_frame;
uint32_t HAL_GetTick(void) { return ticks; }
void HAL_Delay(uint32_t ms) { ticks += ms; }
HAL_StatusTypeDef moteus_can_transmit(FDCAN_HandleTypeDef *bus, const moteus_can_frame_t *f)
{ assert(bus); last_frame = *f; ++transmissions; return tx_result; }
static size_t sample(uint8_t *data, uint8_t mode, float pos, float vel, uint8_t fault)
{
    uint8_t head[] = {0x21,0,mode,0x2e,1};
    memcpy(data,head,sizeof head);
    moteus_encode_value(pos,1,MOTEUS_RES_FLOAT,data+5);
    moteus_encode_value(vel,1,MOTEUS_RES_FLOAT,data+9);
    data[13]=0x21; data[14]=15; data[15]=fault;
    return 16;
}
static void publish(QDDJoint_t *j, uint32_t now, uint8_t mode, float output_rad, uint8_t fault)
{
    ticks=now; uint8_t bytes[64];
    float rev = (float)((double)j->config.motor_zero_rev + (double)j->config.direction * output_rad *
                      j->config.motor_rev_per_joint_rev / 6.283185307179586);
    FDCAN_RxHeaderTypeDef h={.Identifier=(uint32_t)j->motor->id<<8};
    size_t n=sample(bytes,mode,rev,0,fault);
    moteus_process_rx(&h,bytes,(uint32_t)n);
}
static void receive(QDDJoint_t *j, uint32_t now, uint8_t mode, float output_rad, uint8_t fault)
{
    publish(j,now,mode,output_rad,fault);
    qdd_set_output_feedback(j,output_rad,now,true);
    qdd_tick(j,now);
}
static qdd_config_t configuration(void)
{
    qdd_config_t c=qdd_config_unset();
    /* Artificial values confined to tests, not measurements of the arm. */
    c.confirmed=true; c.motor_rev_per_joint_rev=2; c.motor_zero_rev=1;
    c.direction=-1; c.min_rad=-1; c.max_rad=1;
    c.max_velocity_rad_s=.2f; c.max_accel_rad_s2=.1f; c.max_torque_nm=.3f;
    c.position_tolerance_rad=.0008f; c.velocity_tolerance_rad_s=.01f; c.feedback_agreement_rad=.05f;
    c.watchdog_s=.2f; c.command_period_ms=10; c.feedback_timeout_ms=60;
    c.motion_timeout_ms=500; c.settle_samples=3; c.stop_policy=QDD_STOP_COAST;
    return c;
}
static float written(uint16_t wanted)
{
    size_t pos=0;
    while(pos<last_frame.len) {
        uint8_t op=last_frame.data[pos++]; unsigned count=op&3;
        if(!count) count=last_frame.data[pos++];
        unsigned reg=last_frame.data[pos++];
        unsigned res=((op>>2)&3)+1;
        unsigned width=(unsigned)moteus_resolution_size((moteus_resolution_t)res);
        if((op&0xf0)==0) {
            for(unsigned i=0;i<count;++i) {
                float value=moteus_decode_value(last_frame.data+pos,1,(moteus_resolution_t)res);
                pos+=width; if(reg+i==wanted) return value;
            }
        }
    }
    return NAN;
}
static void test_protocol(void)
{
    uint8_t official[]={0x24,4,0,0x0a,0,0x50,0,0,1,0x70,0xff,0x23,0x0d,0x18,0x14,0};
    moteus_result_t result=MOTEUS_RESULT_INIT;
    assert(moteus_parse_response(official,sizeof official,&result)==MOTEUS_OK);
    assert(result.mode==10 && result.fault==0);
    assert(fabsf(result.position-.008f)<1e-6f);
    assert((result.valid_fields&MOTEUS_FEEDBACK_REQUIRED)==MOTEUS_FEEDBACK_REQUIRED);
    uint8_t data[64]; size_t n=sample(data,10,.125f,0,0);
    assert(moteus_parse_response(data,n,&result)==0);
    for(size_t k=1;k<n;++k) {
        moteus_result_t r=MOTEUS_RESULT_INIT;
        int rc=moteus_parse_response(data,k,&r);
        assert(rc!=0 || (r.valid_fields&MOTEUS_FEEDBACK_REQUIRED)!=MOTEUS_FEEDBACK_REQUIRED);
    }
    uint8_t truncated[]={0x2c,4,0,0,0};
    result.position=123;
    assert(moteus_parse_response(truncated,sizeof truncated,&result)!=0 && result.position==123);
    uint8_t overflow[]={0x20,0xff,0xff,0xff,0xff,0x10};
    assert(moteus_parse_response(overflow,sizeof overflow,&result)!=0);
    uint8_t empty[]={0x50}; assert(moteus_parse_response(empty,1,&result)!=0);
    uint8_t garbage[]={0x51}; assert(moteus_parse_response(garbage,1,&result)!=0);
    uint8_t duplicate[]={0x21,0,10,0x21,0,10};
    assert(moteus_parse_response(duplicate,sizeof duplicate,&result)!=0);
    uint8_t extended[]={0x21,0x80,2,1};
    assert(moteus_parse_response(extended,sizeof extended,&result)==0 && result.valid_fields==0);
    data[n++]=0x50; assert(moteus_parse_response(data,n,&result)==0);
    uint8_t bytes[4]; assert(moteus_encode_value(NAN,1,MOTEUS_RES_INT32,bytes)==4);
    assert(isnan(moteus_decode_value(bytes,1,MOTEUS_RES_INT32)));
    moteus_encode_value(INFINITY,1,MOTEUS_RES_INT8,bytes); assert(bytes[0]==127);
    moteus_encode_value(-INFINITY,1,MOTEUS_RES_INT8,bytes); assert(bytes[0]==129);
    moteus_query_resolution_t q={0}; q.mode=q.position=q.velocity=q.torque=MOTEUS_RES_FLOAT;
    moteus_can_frame_t f; assert(moteus_build_query_frame(&f,1,&q)>0);
    assert(f.data[0]==0x1c && f.data[1]==4 && f.data[2]==0);
    moteus_frame_builder_t fb; moteus_frame_init(&fb);
    for(unsigned i=0;i<64;++i) assert(moteus_frame_add_byte(&fb,0));
    assert(!moteus_frame_add_byte(&fb,0) && fb.overflow && fb.pos==64);
    moteus_frame_init(&fb); moteus_frame_add_register(&fb,UINT16_MAX);
    assert(fb.pos==3 && fb.data[0]==0xff && fb.data[1]==0xff && fb.data[2]==3);

    moteus_gpio_result_t gpio={.aux1=11,.aux2=12};
    uint8_t embedded[]={0x29,0x70,0x22,0x5c,1,2}; /* GPIO-looking bytes inside INT32. */
    assert(moteus_parse_gpio_response(embedded,sizeof embedded,&gpio)!=0 && gpio.aux1==11);
    uint8_t gpio_extended[]={0x20,2,0x5c,0xff,0x80,0x50};
    assert(moteus_parse_gpio_response(gpio_extended,sizeof gpio_extended,&gpio)==0);
    assert(gpio.aux1==0xff && gpio.aux2==0x80);
    gpio_extended[5]=0x51;
    assert(moteus_parse_gpio_response(gpio_extended,sizeof gpio_extended,&gpio)!=0);
    moteus_analog_result_t analog={.aux1={123}};
    assert(moteus_parse_analog_response(garbage,sizeof garbage,&analog)!=0 && analog.aux1[0]==123);
    uint8_t adc[]={0x2d,0x60,0,0,0,0,0x50};
    moteus_encode_value(.25f,1,MOTEUS_RES_FLOAT,adc+2);
    assert(moteus_parse_analog_response(adc,5,&analog)!=0 && analog.aux1[0]==123);
    assert(moteus_parse_analog_response(adc,sizeof adc,&analog)==0 && analog.aux1[0]==.25f);
    assert(isnan(analog.aux1[1]) && isnan(analog.aux2[0]));
    uint8_t adc_duplicate[12];memcpy(adc_duplicate,adc,6);memcpy(adc_duplicate+6,adc,6);
    assert(moteus_parse_analog_response(adc_duplicate,sizeof adc_duplicate,&analog)!=0);
    moteus_diagnostic_result_t diagnostic={.channel=7,.len=1,.data={99}};
    uint8_t diag[]={MOTEUS_OP_SERVER_TO_CLIENT,1,3,0};
    assert(moteus_parse_diagnostic_response(diag,sizeof diag,&diagnostic)!=0);
    assert(diagnostic.channel==7 && diagnostic.len==1 && diagnostic.data[0]==99);
}
static void test_joint(void)
{
    FDCAN_HandleTypeDef bus={0};
    QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,1);
    assert(j && transmissions==0);
    assert(!qdd_joint_init(&bus,1,NULL,0,NULL,0,1));
    assert(qdd_start(j,NAN,0)==MOTION_INVALID);
    assert(qdd_start(j,0,0)==MOTION_NOT_CONFIGURED);
    qdd_tick(j,20); assert(transmissions==1 && last_frame.data[0]>=0x10);
    qdd_config_t c=configuration();
    qdd_config_t bad=c; bad.motor_zero_rev=NAN;
    assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED);
    bad=c; bad.direction=0; assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED);
    bad=c; bad.watchdog_s=.01f; assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED);
    /* A finite wire value may still be too coarse for the receiver's float
     * countdown. 4096 seconds never decrements at the reviewed 15-30 kHz. */
    bad=c; bad.watchdog_s=4096.0f; assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED);
    bad=c; bad.watchdog_s=nextafterf(1024.0f,INFINITY);
    assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED);
    bad=c; bad.settle_samples=2; assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED);
    assert(qdd_configure(j,&c)==MOTION_OK);
    assert(qdd_start(j,0,20)==MOTION_UNHOMED);
    receive(j,30,0,0,0); qdd_set_reference_valid(j,true);
    qdd_set_output_feedback(j,.2f,30,true);
    assert(qdd_preflight(j,0,30)==MOTION_DEVICE_FAULT);
    qdd_set_output_feedback(j,0,30,true);
    assert(qdd_preflight(j,INFINITY,30)==MOTION_INVALID);
    assert(qdd_preflight(j,1.01f,30)==MOTION_INVALID);
    assert(qdd_preflight(j,-1,30)==MOTION_OK && qdd_preflight(j,1,30)==MOTION_OK);
    assert(qdd_start(j,.25f,30)==MOTION_OK);
    assert(fabsf(written(MOTEUS_REG_POSITION)-(1-.25f*2/6.283185307179586f))<1e-6f);
    assert(fabsf(written(MOTEUS_REG_WATCHDOG_TIMEOUT)-.2f)<1e-6f);
    assert(fabsf(written(MOTEUS_REG_VELOCITY_LIMIT)-.2f*2/6.283185307179586f)<1e-6f);
    assert(fabsf(written(MOTEUS_REG_ACCEL_LIMIT)-.1f*2/6.283185307179586f)<1e-6f);
    assert(qdd_start(j,0,30)==MOTION_BUSY);
    receive(j,40,10,.25f,0); assert(j->is_busy);
    receive(j,50,10,.25f,0); assert(j->is_busy);
    /* Repeated ticks with one sample cannot satisfy consecutive measurements. */
    qdd_tick(j,51); qdd_tick(j,52); assert(j->is_busy);
    receive(j,60,10,.25f,0); assert(j->is_busy);
    receive(j,70,10,.25f,0); assert(!j->is_busy && qdd_status(j,70)==MOTION_OK);
    unsigned tx=transmissions; qdd_tick(j,80); assert(transmissions==tx+1); /* hold heartbeat */
    /* A failed target while already holding must not be retried as a heartbeat. */
    tx_result=HAL_ERROR;
    assert(qdd_start(j,-.25f,80)==MOTION_COMM && !j->holding && j->target_rad==.25f);
    tx_result=HAL_OK;
    receive(j,81,0,.25f,0); assert(qdd_recover(j,81)==MOTION_OK);
    qdd_set_reference_valid(j,true); assert(qdd_start(j,.25f,81)==MOTION_OK);
    uint8_t bytes[64]; FDCAN_RxHeaderTypeDef h={.Identifier=0x100};
    unsigned rx=j->motor->rx_count; ticks=81;
    uint8_t broken[]={0x2c,4,0}; moteus_process_rx(&h,broken,sizeof broken);
    assert(j->motor->rx_count==rx && j->motor->invalid_rx_count==1 && j->motor->last_rx_ms==81);
    size_t n=sample(bytes,10,1,0,0);
    h.Identifier=0x101; moteus_process_rx(&h,bytes,(uint32_t)n); assert(j->motor->rx_count==rx);
    h.Identifier=0x100; h.RxFrameType=FDCAN_REMOTE_FRAME;
    moteus_process_rx(&h,bytes,(uint32_t)n); assert(j->motor->rx_count==rx);
    qdd_tick(j,131); assert(j->fault==MOTION_COMM && !j->calibrated && !j->is_busy);
    receive(j,140,0,.25f,0); assert(j->stop_acknowledged);
    assert(qdd_recover(j,140)==MOTION_OK && !j->calibrated);
    qdd_set_reference_valid(j,true); assert(qdd_start(j,.25f,140)==MOTION_OK);
    receive(j,150,10,.25f,1); assert(j->fault==MOTION_DEVICE_FAULT && !j->is_busy);
    receive(j,160,0,.25f,0); assert(qdd_recover(j,160)==MOTION_OK);
    qdd_set_reference_valid(j,true); tx_result=HAL_ERROR;
    assert(qdd_start(j,0,160)==MOTION_COMM); tx_result=HAL_OK;
    assert(qdd_recover(j,160)==MOTION_OK);
    qdd_set_reference_valid(j,true); assert(qdd_start(j,0,160)==MOTION_OK);
    for(unsigned t=170;t<660;t+=10) receive(j,t,10,.25f,0);
    receive(j,660,10,.25f,0); assert(j->fault==MOTION_TIMEOUT);
    receive(j,670,0,.25f,0); assert(qdd_recover(j,670)==MOTION_OK);
    qdd_set_reference_valid(j,true); assert(qdd_start(j,0,670)==MOTION_OK);
    qdd_tick(j,731); assert(j->fault==MOTION_STALE);
    receive(j,740,0,.25f,0); assert(qdd_recover(j,740)==MOTION_OK);
    moteus_motor_t *dead=j->motor;
    qdd_joint_destroy(j);
    tx=transmissions;
    assert(moteus_begin_query(dead)==HAL_ERROR && moteus_begin_stop(dead)==HAL_ERROR);
    assert(moteus_get_last_error(dead)==MOTEUS_ERR_INVALID_PARAM && transmissions==tx);
    moteus_motor_t foreign={0};
    assert(moteus_begin_query(&foreign)==HAL_ERROR && transmissions==tx);
    for(unsigned i=0;i<10;++i) { j=qdd_joint_init(&bus,1,NULL,0,NULL,0,1); assert(j); qdd_joint_destroy(j); }
    j=qdd_joint_init(&bus,1,NULL,0,NULL,0,1); c=configuration(); c.stop_policy=QDD_STOP_BRAKE;
    assert(qdd_configure(j,&c)==0); tx=transmissions;
    assert(qdd_stop(j,700)==0 && transmissions==tx); /* passive stop cannot energize */
    QDDJoint_t *other=qdd_joint_init(&bus,2,NULL,0,NULL,0,1); assert(other);
    tx=transmissions; qdd_tick(j,800);
    assert(transmissions==tx+1 && moteus_get_dest_id(last_frame.id)==1 && other->motor->tx_count==0);
    qdd_joint_destroy(other); qdd_joint_destroy(j);
}
static void test_rx_order_stop_and_conversion(void)
{
    FDCAN_HandleTypeDef bus={0};
    QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
    qdd_config_t c=configuration();
    assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,10,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    unsigned tx=transmissions;
    /* Actual runtime receives motor frames before dispatching host commands. */
    publish(j,20,MOTEUS_MODE_POSITION,1.5f,0);
    assert(qdd_start(j,0,20)==MOTION_INVALID && transmissions==tx);
    publish(j,21,MOTEUS_MODE_STOPPED,0,0);
    assert(qdd_feedback_age(j,21)==0 && qdd_preflight(j,0,21)==MOTION_OK);
    qdd_tick(j,21);
    assert(qdd_configure(j,&j->config)==MOTION_OK); /* aliased input is supported */
    qdd_set_reference_valid(j,true);
    assert(qdd_preflight(j,0,21)==MOTION_STALE); /* pre-configuration sample excluded */
    publish(j,22,MOTEUS_MODE_STOPPED,0,0);
    assert(qdd_start(j,.25f,22)==MOTION_OK);
    receive(j,23,MOTEUS_MODE_POSITION,0,0);
    assert(qdd_stop(j,24)==MOTION_OK && j->stop_pending);
    tx=transmissions;uint32_t stop_time=j->stop_started_ms,stop_rx=j->stop_rx_count;
    assert(qdd_stop(j,25)==MOTION_OK && transmissions==tx && j->stop_pending);
    assert(j->stop_started_ms==stop_time && j->stop_rx_count==stop_rx);
    qdd_set_reference_valid(j,true);assert(!j->calibrated);
    receive(j,84,MOTEUS_MODE_STOPPED,0,0); /* exactly at deadline: too late */
    assert(j->fault==MOTION_TIMEOUT && !j->stop_pending && !j->stop_acknowledged);
    assert(qdd_recover(j,84)==MOTION_OK);
    receive(j,85,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,0,85)==MOTION_OK);
    qdd_set_reference_valid(j,false);
    assert(j->fault==MOTION_UNHOMED && !j->is_busy && !j->holding && j->stop_pending);
    receive(j,86,MOTEUS_MODE_STOPPED,0,0);assert(qdd_recover(j,86)==MOTION_OK);
    qdd_joint_destroy(j);

    j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);c.stop_policy=QDD_STOP_HOLD;
    assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,100,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,.5f,100)==MOTION_OK);
    qdd_set_reference_valid(j,true);assert(j->calibrated); /* no active reference mutation */
    receive(j,110,MOTEUS_MODE_POSITION,.1f,0);
    publish(j,115,MOTEUS_MODE_POSITION,.2f,0); /* latest sample not ticked */
    assert(qdd_stop(j,115)==MOTION_OK && j->holding && j->stop_pending);
    assert(fabsf(j->target_rad-.2f)<1e-6f);
    assert(fabsf(written(MOTEUS_REG_POSITION)-(1-.2f*2/6.283185307179586f))<1e-6f);
    tx=transmissions;assert(qdd_stop(j,120)==MOTION_OK && transmissions==tx && j->stop_started_ms==115);
    receive(j,121,MOTEUS_MODE_POSITION,.2f,0);assert(j->stop_acknowledged);
    assert(qdd_recover(j,121)==MOTION_BUSY); /* holding torque is never silently released */
    publish(j,122,MOTEUS_MODE_STOPPED,.2f,0);qdd_tick(j,132);
    assert(qdd_recover(j,132)==MOTION_OK);qdd_joint_destroy(j);

    j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);c=configuration();
    assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,150,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,.1f,150)==MOTION_OK);
    publish(j,151,MOTEUS_MODE_POSITION,0,0);qdd_tick(j,151); /* no new external sample */
    assert(j->controller_position_seen);
    receive(j,152,MOTEUS_MODE_STOPPED,0,0);
    assert(j->fault==MOTION_DEVICE_FAULT && !j->holding);
    receive(j,153,MOTEUS_MODE_STOPPED,0,0);assert(qdd_recover(j,153)==MOTION_OK);
    qdd_joint_destroy(j);

    j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);c=configuration();
    qdd_config_t bad=c;bad.motor_zero_rev=1e20f;
    assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED); /* float loses the whole joint interval */
    bad=c;bad.motor_rev_per_joint_rev=FLT_TRUE_MIN;
    assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED); /* rate underflows to zero */
    bad=c;bad.motor_rev_per_joint_rev=FLT_MAX;bad.motor_zero_rev=FLT_MAX*.9f;
    bad.min_rad=-1;bad.max_rad=-.5f;
    assert(qdd_configure(j,&bad)==MOTION_NOT_CONFIGURED); /* direction-aware wire overflow */
    c.motor_zero_rev=0;c.motor_rev_per_joint_rev=FLT_MAX/2;c.direction=1;c.min_rad=-4;c.max_rad=4;
    assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,200,MOTEUS_MODE_STOPPED,3,0);qdd_set_reference_valid(j,true);
    assert(isfinite(j->measured_rad) && fabsf(j->measured_rad-3)<1e-6f);
    assert(qdd_preflight(j,3,200)==MOTION_OK); /* finite final result despite float intermediate overflow */
    qdd_joint_destroy(j);

    j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);c=configuration();c.stop_policy=QDD_STOP_HOLD;
    assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,UINT32_MAX-5,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,.1f,UINT32_MAX-5)==MOTION_OK);
    receive(j,2,MOTEUS_MODE_POSITION,0,0);assert(qdd_feedback_age(j,3)==1);
    assert(qdd_stop(j,3)==MOTION_OK);
    receive(j,4,MOTEUS_MODE_POSITION,0,0);assert(j->stop_acknowledged && j->holding);
    ticks=13;FDCAN_RxHeaderTypeDef h={.Identifier=0x100};uint8_t broken[]={0x2c,4,0};
    moteus_process_rx(&h,broken,sizeof broken);tx=transmissions;qdd_tick(j,13);
    assert(j->fault==MOTION_COMM && !j->holding && !j->is_busy);
    assert(transmissions==tx+1 && last_frame.data[0]>=0x10); /* query, no hold renewal */
    receive(j,14,MOTEUS_MODE_STOPPED,0,0);assert(qdd_recover(j,14)==MOTION_OK);
    qdd_joint_destroy(j);
}
static void test_commanded_torque_limit(void)
{
    FDCAN_HandleTypeDef bus={0};
    QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
    qdd_config_t c=configuration();c.stop_policy=QDD_STOP_HOLD;
    assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,10,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,.25f,10)==MOTION_OK);
    receive(j,20,MOTEUS_MODE_POSITION,0,102);
    assert(j->fault==MOTION_OK&&j->is_busy&&j->holding);
    assert(written(MOTEUS_REG_MODE)==MOTEUS_MODE_POSITION&&j->motor->result.fault==102);
    for(unsigned now=30;now<=60;now+=10) receive(j,now,MOTEUS_MODE_POSITION,.25f,102);
    assert(!j->is_busy&&qdd_status(j,60)==MOTION_OK);
    assert(qdd_stop(j,61)==MOTION_OK&&j->holding&&j->stop_pending);
    receive(j,62,MOTEUS_MODE_POSITION,.25f,102);
    assert(j->stop_acknowledged&&!j->stop_pending&&j->holding);
    unsigned tx=transmissions;qdd_tick(j,72);
    assert(transmissions==tx+1&&written(MOTEUS_REG_MODE)==MOTEUS_MODE_POSITION);
    assert(qdd_recover(j,72)==MOTION_BUSY);
    receive(j,82,MOTEUS_MODE_STOPPED,.25f,0);
    assert(qdd_recover(j,82)==MOTION_OK);qdd_joint_destroy(j);

    /* Thermal/position/unknown limitations and real fault/timeout modes keep
     * their existing rejection policy, including code102 outside POSITION. */
    const uint8_t modes[]={MOTEUS_MODE_POSITION,MOTEUS_MODE_POSITION,MOTEUS_MODE_POSITION,
        MOTEUS_MODE_POSITION,MOTEUS_MODE_FAULT,MOTEUS_MODE_TIMEOUT,MOTEUS_MODE_STOPPED,MOTEUS_MODE_BRAKE};
    const uint8_t codes[]={100,101,103,110,102,102,102,102};
    for(unsigned i=0;i<sizeof(codes);++i) {
        j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);c=configuration();
        assert(qdd_configure(j,&c)==MOTION_OK);
        receive(j,100,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
        assert(qdd_start(j,.25f,100)==MOTION_OK);
        receive(j,110,modes[i],0,codes[i]);
        assert(j->fault==MOTION_DEVICE_FAULT&&!j->is_busy&&!j->holding);
        receive(j,120,MOTEUS_MODE_STOPPED,0,0);
        assert(qdd_recover(j,120)==MOTION_OK);qdd_joint_destroy(j);
    }
}
int main(void) { test_protocol(); test_joint(); test_rx_order_stop_and_conversion(); test_commanded_torque_limit(); puts("QDD/protocol tests passed"); return 0; }
