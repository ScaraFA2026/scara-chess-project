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
static void publish_wire(QDDJoint_t *j, uint32_t now, uint8_t mode, float rev, uint8_t fault)
{
    ticks=now; uint8_t bytes[64];
    FDCAN_RxHeaderTypeDef h={.Identifier=(uint32_t)j->motor->id<<8};
    size_t n=sample(bytes,mode,rev,0,fault);
    moteus_process_rx(&h,bytes,(uint32_t)n);
}
static void publish(QDDJoint_t *j, uint32_t now, uint8_t mode, float output_rad, uint8_t fault)
{
    float rev = (float)((double)j->config.motor_zero_rev + (double)j->config.direction * output_rad *
                      j->config.motor_rev_per_joint_rev / 6.283185307179586);
    publish_wire(j,now,mode,rev,fault);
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
    assert(qdd_recover(j,132)==MOTION_BUSY); /* Last output sample still reports motion. */
    receive(j,133,MOTEUS_MODE_STOPPED,.2f,0);
    assert(qdd_recover(j,133)==MOTION_OK);qdd_joint_destroy(j);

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
static void test_endpoint_wire_roundtrip(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(unsigned conversion=0;conversion<2;++conversion)
    for(int direction=-1;direction<=1;direction+=2)for(int endpoint=-1;endpoint<=1;endpoint+=2) {
        QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
        qdd_config_t c=configuration();
        c.motor_zero_rev=conversion?0:2.5f;c.motor_rev_per_joint_rev=conversion?9:3;c.direction=(int8_t)direction;
        assert(qdd_configure(j,&c)==MOTION_OK);
        receive(j,100,MOTEUS_MODE_STOPPED,.99f*endpoint,0);qdd_set_reference_valid(j,true);
        assert(qdd_start(j,(float)endpoint,100)==MOTION_OK);
        const float wire=written(MOTEUS_REG_POSITION);
        double decoded=((double)wire-c.motor_zero_rev)*6.283185307179586/c.motor_rev_per_joint_rev*direction;
        assert(decoded>=c.min_rad&&decoded<=c.max_rad&&fabs(decoded-endpoint)<=c.position_tolerance_rad);
        /* Echo the actual transmitted binary32 value, not a fresh conversion
         * from application radians that could hide outward rounding. */
        for(unsigned now=110;now<=140;now+=10) {
            publish_wire(j,now,MOTEUS_MODE_POSITION,wire,0);
            qdd_set_output_feedback(j,(float)endpoint,now,true);qdd_tick(j,now);
            assert(j->fault==MOTION_OK&&j->measured_rad>=c.min_rad&&j->measured_rad<=c.max_rad);
            assert(fabsf(j->measured_rad-endpoint)<=c.position_tolerance_rad);
        }
        assert(!j->is_busy&&qdd_status(j,140)==MOTION_OK);
        assert(qdd_stop(j,141)==MOTION_OK);
        publish_wire(j,142,MOTEUS_MODE_STOPPED,wire,0);qdd_tick(j,142);
        assert(qdd_recover(j,142)==MOTION_OK);qdd_joint_destroy(j);
    }
}
static void test_feedback_precision(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(int direction=-1;direction<=1;direction+=2) {
        qdd_config_t c=configuration();c.motor_zero_rev=0;c.motor_rev_per_joint_rev=3;
        c.direction=(int8_t)direction;c.position_tolerance_rad=1e-9f;
        QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
        /* Float telemetry rounds to exactly one, hiding error above this
         * synthetic tolerance. Such a configuration must not be accepted. */
        assert(qdd_configure(j,&c)==MOTION_NOT_CONFIGURED);qdd_joint_destroy(j);
        c=configuration();c.motor_zero_rev=0;c.motor_rev_per_joint_rev=9;c.direction=(int8_t)direction;
        j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);assert(qdd_configure(j,&c)==MOTION_OK);
        receive(j,100,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
        assert(qdd_start(j,.5f,100)==MOTION_OK);
        float outside=(float)((double)direction*9/6.283185307179586);
        double actual=(double)outside*6.283185307179586/9*direction;
        assert(actual>1&&(float)actual==1); /* Rounding must not hide the bound violation. */
        publish_wire(j,110,MOTEUS_MODE_POSITION,outside,0);
        publish(j,110,MOTEUS_MODE_POSITION,.5f,0);qdd_tick(j,110);
        assert(j->fault==MOTION_INVALID&&!j->is_busy);
        receive(j,111,MOTEUS_MODE_STOPPED,.5f,0);
        assert(qdd_recover(j,111)==MOTION_BUSY);
        receive(j,112,MOTEUS_MODE_STOPPED,.5f,0);
        assert(qdd_recover(j,112)==MOTION_OK);qdd_joint_destroy(j);
    }
    for(unsigned agreement=0;agreement<2;++agreement) {
        qdd_config_t c=configuration();c.motor_zero_rev=0;c.motor_rev_per_joint_rev=3;c.direction=1;
        c.min_rad=-.5f;c.max_rad=.5f;c.position_tolerance_rad=5e-9f;
        if(agreement)c.feedback_agreement_rad=5e-9f;
        QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);assert(qdd_configure(j,&c)==MOTION_OK);
        receive(j,200,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
        assert(qdd_start(j,.25f,200)==MOTION_OK);
        float offset=nextafterf(written(MOTEUS_REG_POSITION),INFINITY);
        double actual=(double)offset*6.283185307179586/3;
        assert((float)actual==.25f&&fabs(actual-.25)>c.position_tolerance_rad);
        for(unsigned now=210;now<=250;now+=10) {
            publish_wire(j,now,MOTEUS_MODE_POSITION,offset,0);
            qdd_set_output_feedback(j,.25f,now,true);qdd_tick(j,now);
        }
        if(agreement)assert(j->fault==MOTION_DEVICE_FAULT&&!j->is_busy);
        else assert(j->fault==MOTION_OK&&j->is_busy&&j->settled_samples==0);
        (void)qdd_stop(j,251);receive(j,252,MOTEUS_MODE_STOPPED,0,0);
        assert(qdd_recover(j,252)==MOTION_BUSY);
        receive(j,253,MOTEUS_MODE_STOPPED,0,0);
        assert(qdd_recover(j,253)==MOTION_OK);qdd_joint_destroy(j);
    }
}
static void test_batched_limit_observation(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(int policy=QDD_STOP_COAST;policy<=QDD_STOP_HOLD;++policy) {
        QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
        qdd_config_t c=configuration();c.stop_policy=(qdd_stop_policy_t)policy;
        assert(qdd_configure(j,&c)==MOTION_OK);
        receive(j,100,MOTEUS_MODE_STOPPED,.99f,0);qdd_set_reference_valid(j,true);
        assert(qdd_start(j,.999f,100)==MOTION_OK);
        receive(j,110,MOTEUS_MODE_POSITION,.999f,0);
        unsigned tx=transmissions;
        publish(j,111,MOTEUS_MODE_POSITION,1.0001f,0);
        publish(j,111,MOTEUS_MODE_POSITION,.9999f,0);
        qdd_set_output_feedback(j,.9999f,111,true);
        assert(transmissions==tx); /* Observation cannot emit control traffic. */
        assert(qdd_status(j,111)==MOTION_INVALID&&qdd_preflight(j,0,111)==MOTION_INVALID);
        qdd_tick(j,111);
        assert(j->fault==MOTION_INVALID&&!j->is_busy&&!j->calibrated&&j->stop_pending);
        if(policy==QDD_STOP_HOLD)assert(j->holding&&fabsf(j->target_rad-.9999f)<1e-6f);
        else assert(!j->holding);
        uint8_t expected=policy==QDD_STOP_COAST?MOTEUS_MODE_STOPPED:
            policy==QDD_STOP_BRAKE?MOTEUS_MODE_BRAKE:MOTEUS_MODE_POSITION;
        receive(j,112,expected,.9999f,0);assert(j->stop_acknowledged&&!j->stop_pending);
        qdd_set_reference_valid(j,true);assert(!j->calibrated);
        assert(qdd_start(j,0,112)==MOTION_INVALID);
        if(policy==QDD_STOP_HOLD) {
            tx=transmissions;qdd_tick(j,121);
            assert(transmissions==tx+1&&written(MOTEUS_REG_MODE)==MOTEUS_MODE_POSITION);
            assert(qdd_recover(j,121)==MOTION_BUSY);
        } else assert(qdd_recover(j,172)==MOTION_STALE);
        receive(j,173,MOTEUS_MODE_POSITION,.9999f,0);
        assert(qdd_recover(j,173)!=MOTION_OK);
        receive(j,184,MOTEUS_MODE_STOPPED,.9999f,0);
        assert(qdd_recover(j,184)==MOTION_OK&&!j->calibrated);
        qdd_set_reference_valid(j,true);assert(qdd_start(j,.999f,184)==MOTION_OK);
        receive(j,185,MOTEUS_MODE_POSITION,.9999f,0);
        assert(qdd_stop(j,186)==MOTION_OK);
        receive(j,187,expected,.9999f,0);
        receive(j,198,MOTEUS_MODE_STOPPED,.9999f,0);
        assert(qdd_recover(j,198)==MOTION_OK);qdd_joint_destroy(j);
    }
}
static void test_batched_modes_and_recovery(void)
{
    FDCAN_HandleTypeDef bus={0};
    const uint8_t violations[]={MOTEUS_MODE_STOPPED,MOTEUS_MODE_FAULT,MOTEUS_MODE_TIMEOUT};
    for(unsigned k=0;k<sizeof violations;++k) {
        QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
        qdd_config_t c=configuration();assert(qdd_configure(j,&c)==MOTION_OK);
        receive(j,100,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
        assert(qdd_start(j,.25f,100)==MOTION_OK);
        /* A stopped response queued before POSITION begins is allowed during
         * startup grace. Once POSITION has been observed, departure is not. */
        publish(j,101,MOTEUS_MODE_STOPPED,0,0);
        publish(j,101,MOTEUS_MODE_POSITION,0,0);
        qdd_set_output_feedback(j,0,101,true);qdd_tick(j,101);
        assert(j->fault==MOTION_OK&&j->is_busy&&j->controller_position_seen);
        unsigned tx=transmissions;
        publish(j,102,violations[k],0,0);
        publish(j,102,MOTEUS_MODE_POSITION,0,0);
        assert(transmissions==tx&&qdd_status(j,102)==MOTION_DEVICE_FAULT);
        qdd_tick(j,102);
        assert(j->fault==MOTION_DEVICE_FAULT&&!j->is_busy&&j->stop_pending);
        receive(j,103,MOTEUS_MODE_STOPPED,0,0);
        assert(qdd_recover(j,163)==MOTION_STALE);
        assert(j->observed_fault==MOTION_DEVICE_FAULT);
        receive(j,164,MOTEUS_MODE_STOPPED,0,0);
        assert(qdd_recover(j,164)==MOTION_OK&&!j->calibrated);
        assert(j->observed_fault==MOTION_OK);qdd_joint_destroy(j);
    }
    /* Adversarial fault/healthy batches are a transport-level contract test;
     * they do not assert autonomous recovery behavior in controller firmware. */
    QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
    QDDJoint_t *other=qdd_joint_init(&bus,2,NULL,0,NULL,0,0);
    qdd_config_t c=configuration();
    assert(qdd_configure(j,&c)==MOTION_OK&&qdd_configure(other,&c)==MOTION_OK);
    receive(j,200,MOTEUS_MODE_STOPPED,0,0);
    receive(other,200,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(other,true);
    publish(j,201,MOTEUS_MODE_FAULT,0,1);
    publish(j,201,MOTEUS_MODE_STOPPED,0,0);
    assert(qdd_configure(j,&c)==MOTION_OK); /* Configuration is not recovery. */
    qdd_set_reference_valid(j,true);
    assert(!j->calibrated&&qdd_status(j,201)==MOTION_DEVICE_FAULT);
    assert(qdd_status(other,201)==MOTION_OK); /* Latches are per motor. */
    assert(qdd_recover(j,201)==MOTION_STALE); /* Must sample after configure. */
    receive(j,202,MOTEUS_MODE_STOPPED,0,0);
    assert(j->fault==MOTION_DEVICE_FAULT);
    assert(qdd_recover(j,202)==MOTION_OK&&!j->calibrated);
    qdd_set_reference_valid(j,true);assert(qdd_status(j,202)==MOTION_OK);
    qdd_joint_destroy(j);qdd_joint_destroy(other);
}
static void test_distinct_output_sample_settling(void)
{
    FDCAN_HandleTypeDef bus={0};
    QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
    qdd_config_t c=configuration();assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,100,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,0,100)==MOTION_OK);
    receive(j,110,MOTEUS_MODE_POSITION,0,0);assert(j->settled_samples==1);
    /* New CAN samples cannot reuse one independent output encoder sample. */
    for(unsigned t=111;t<=113;++t) {
        publish(j,t,MOTEUS_MODE_POSITION,0,0);qdd_tick(j,t);
    }
    assert(j->is_busy&&j->settled_samples==1);
    receive(j,120,MOTEUS_MODE_POSITION,0,0);assert(j->is_busy&&j->settled_samples==2);
    receive(j,130,MOTEUS_MODE_POSITION,0,0);assert(!j->is_busy&&qdd_status(j,130)==MOTION_OK);
    assert(qdd_stop(j,131)==MOTION_OK);receive(j,132,MOTEUS_MODE_STOPPED,0,0);
    assert(qdd_recover(j,132)==MOTION_OK);qdd_joint_destroy(j);
}
static void readonly_check(QDDJoint_t *j, uint32_t now,
    motion_result_t validation, motion_result_t status)
{
    QDDJoint_t before;
    moteus_motor_t motor_before;
    moteus_can_frame_t frame_before;
    memcpy(&before,j,sizeof before);
    memcpy(&motor_before,j->motor,sizeof motor_before);
    memcpy(&frame_before,&last_frame,sizeof frame_before);
    uint32_t sent_before=transmissions;
    for(unsigned repeat=0;repeat<3;++repeat) {
        assert(qdd_validate_active(j,now)==validation);
        assert(qdd_status(j,now)==status);
    }
    assert(memcmp(j,&before,sizeof before)==0);
    assert(memcmp(j->motor,&motor_before,sizeof motor_before)==0);
    assert(memcmp(&last_frame,&frame_before,sizeof last_frame)==0);
    assert(transmissions==sent_before);
}
static QDDJoint_t *active(FDCAN_HandleTypeDef *bus, qdd_stop_policy_t policy, float target)
{
    QDDJoint_t *j=qdd_joint_init(bus,1,NULL,0,NULL,0,0);
    qdd_config_t c=configuration();c.stop_policy=policy;
    assert(j&&qdd_configure(j,&c)==MOTION_OK);
    receive(j,100,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,target,100)==MOTION_OK);
    return j;
}
static void stopped_cleanup(QDDJoint_t *j,uint32_t now)
{
    (void)qdd_stop(j,now);
    receive(j,now+11,MOTEUS_MODE_STOPPED,0,0);
    receive(j,now+12,MOTEUS_MODE_STOPPED,0,0); /* Measured stationary output after any cleanup jump. */
    assert(qdd_recover(j,now+12)==MOTION_OK);
    qdd_joint_destroy(j);
}
static void test_passive_validation(void)
{
    FDCAN_HandleTypeDef bus={0};QDDJoint_t empty={0};
    assert(qdd_validate_active(NULL,0)==MOTION_INVALID);
    assert(qdd_validate_active(&empty,0)==MOTION_INVALID);
    QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);assert(j);
    readonly_check(j,UINT32_MAX,MOTION_OK,MOTION_NOT_CONFIGURED);
    qdd_config_t c=configuration();assert(qdd_configure(j,&c)==MOTION_OK);
    readonly_check(j,UINT32_MAX,MOTION_OK,MOTION_UNHOMED);
    /* Passive devices do not need feedback/reference for unrelated outputs,
     * but a received controller fault still gates dispatch before tick. */
    publish(j,100,MOTEUS_MODE_FAULT,0,1);
    readonly_check(j,100,MOTION_DEVICE_FAULT,MOTION_DEVICE_FAULT);
    receive(j,101,MOTEUS_MODE_STOPPED,0,0);
    assert(qdd_recover(j,101)==MOTION_OK);qdd_joint_destroy(j);
}
static void test_startup_and_settling_validation(void)
{
    FDCAN_HandleTypeDef bus={0};
    QDDJoint_t *j=active(&bus,QDD_STOP_COAST,0);
    readonly_check(j,100,MOTION_OK,MOTION_BUSY);
    publish(j,101,MOTEUS_MODE_STOPPED,0,0);qdd_set_output_feedback(j,0,101,true);
    readonly_check(j,101,MOTION_OK,MOTION_BUSY);
    assert(!j->controller_position_seen);qdd_tick(j,101);
    assert(!j->controller_position_seen&&j->fault==MOTION_OK);
    /* Inspecting the fresh POSITION must not consume the sample or settle. */
    publish(j,110,MOTEUS_MODE_POSITION,0,0);qdd_set_output_feedback(j,0,110,true);
    assert(j->settled_samples==0);
    readonly_check(j,110,MOTION_OK,MOTION_BUSY);
    qdd_tick(j,110);assert(j->settled_samples==1&&j->is_busy);
    receive(j,120,MOTEUS_MODE_POSITION,0,0);assert(j->settled_samples==2);
    publish(j,130,MOTEUS_MODE_POSITION,0,0);qdd_set_output_feedback(j,0,130,true);
    readonly_check(j,130,MOTION_OK,MOTION_BUSY);assert(j->settled_samples==2);
    qdd_tick(j,130);assert(!j->is_busy&&j->settled_samples==3);
    readonly_check(j,130,MOTION_OK,MOTION_OK);stopped_cleanup(j,131);
    j=active(&bus,QDD_STOP_COAST,.25f);
    publish(j,159,MOTEUS_MODE_STOPPED,0,0);qdd_set_output_feedback(j,0,159,true);
    readonly_check(j,159,MOTION_OK,MOTION_BUSY);
    publish(j,160,MOTEUS_MODE_STOPPED,0,0);qdd_set_output_feedback(j,0,160,true);
    readonly_check(j,160,MOTION_DEVICE_FAULT,MOTION_DEVICE_FAULT);
    qdd_tick(j,160);assert(j->fault==MOTION_DEVICE_FAULT);stopped_cleanup(j,161);
}
static void test_active_fault_validation(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(unsigned failure=0;failure<6;++failure) {
        QDDJoint_t *j=active(&bus,QDD_STOP_COAST,.25f);
        motion_result_t expected=MOTION_STALE;uint32_t now=160;
        if(failure==0) qdd_set_output_feedback(j,0,now,true); /* stale motor only */
        if(failure==1) publish(j,now,MOTEUS_MODE_POSITION,0,0); /* stale encoder only */
        if(failure==2) {
            now=110;expected=MOTION_INVALID;
            publish(j,now,MOTEUS_MODE_POSITION,0,0);qdd_set_output_feedback(j,2,now,true);
        }
        if(failure==3) {
            now=600;expected=MOTION_TIMEOUT;
            publish(j,now,MOTEUS_MODE_POSITION,0,0);qdd_set_output_feedback(j,0,now,true);
        }
        if(failure==4) {
            now=110;expected=MOTION_COMM;ticks=now;
            uint8_t malformed[]={0x51};
            FDCAN_RxHeaderTypeDef h={.Identifier=(uint32_t)j->motor->id<<8};
            moteus_process_rx(&h,malformed,sizeof malformed);
            /* Latest good fields cannot erase the unconsumed malformed event. */
            publish(j,now,MOTEUS_MODE_POSITION,0,0);qdd_set_output_feedback(j,0,now,true);
        }
        if(failure==5) {
            now=110;expected=MOTION_INVALID;
            publish(j,now,MOTEUS_MODE_POSITION,1.1f,0);
            publish(j,now,MOTEUS_MODE_POSITION,0,0);qdd_set_output_feedback(j,0,now,true);
        }
        assert(j->fault==MOTION_OK);
        readonly_check(j,now,expected,expected);
        qdd_tick(j,now);assert(j->fault==expected&&!j->is_busy);
        readonly_check(j,now+1,expected,expected); /* latched rejection stays read-only */
        stopped_cleanup(j,now+1);
    }
}
static void test_idle_hold_drift_validation(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(int direction=-1;direction<=1;direction+=2) {
        QDDJoint_t *j=active(&bus,QDD_STOP_COAST,0);
        for(unsigned now=110;now<=130;now+=10)receive(j,now,MOTEUS_MODE_POSITION,0,0);
        assert(j->holding&&j->calibrated&&!j->is_busy);
        readonly_check(j,130,MOTION_OK,MOTION_OK);
        /* An encoder job can finish after tick consumed the CAN sample.
         * Benign skew within target tolerance stays valid; either direction
         * outside tolerance must reject before waiting for another CAN frame. */
        qdd_set_output_feedback(j,direction*.0004f,131,true);
        assert(j->motor->rx_count==j->consumed_rx);
        readonly_check(j,131,MOTION_OK,MOTION_OK);qdd_tick(j,131);assert(j->fault==MOTION_OK);
        qdd_set_output_feedback(j,direction*.01f,132,true);
        assert(j->motor->rx_count==j->consumed_rx);
        readonly_check(j,132,MOTION_DEVICE_FAULT,MOTION_DEVICE_FAULT);
        qdd_tick(j,132);assert(j->fault==MOTION_DEVICE_FAULT&&!j->is_busy);
        stopped_cleanup(j,133);
    }
}
static void test_idle_hold_freshness_boundary(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(unsigned motor_stale=0;motor_stale<2;++motor_stale) {
        QDDJoint_t *j=active(&bus,QDD_STOP_COAST,0);
        for(unsigned now=110;now<=130;now+=10)receive(j,now,MOTEUS_MODE_POSITION,0,0);
        assert(j->holding&&!j->is_busy&&j->calibrated);
        readonly_check(j,189,MOTION_OK,MOTION_OK);
        if(motor_stale)qdd_set_output_feedback(j,0,190,true);
        else publish(j,190,MOTEUS_MODE_POSITION,0,0);
        readonly_check(j,190,MOTION_STALE,MOTION_STALE);
        qdd_tick(j,190);assert(j->fault==MOTION_STALE&&!j->calibrated);
        stopped_cleanup(j,191);
    }
}
static void test_stop_hold_validation(void)
{
    FDCAN_HandleTypeDef bus={0};QDDJoint_t *j=active(&bus,QDD_STOP_HOLD,0);
    receive(j,110,MOTEUS_MODE_POSITION,0,0);
    assert(qdd_stop(j,111)==MOTION_OK&&j->holding&&!j->calibrated&&j->stop_pending);
    readonly_check(j,111,MOTION_OK,MOTION_UNHOMED);
    publish(j,112,MOTEUS_MODE_POSITION,0,0);qdd_set_output_feedback(j,0,112,true);
    readonly_check(j,112,MOTION_OK,MOTION_UNHOMED);
    assert(j->stop_pending&&!j->stop_acknowledged);
    qdd_tick(j,112);assert(!j->stop_pending&&j->stop_acknowledged&&j->holding);
    readonly_check(j,112,MOTION_OK,MOTION_UNHOMED);
    /* This API deliberately does not certify post-STOP HOLD freshness or
     * completion. The runtime STOP supervisor and tick retain those duties. */
    readonly_check(j,172,MOTION_OK,MOTION_UNHOMED);
    assert(qdd_recover(j,172)==MOTION_BUSY);
    receive(j,173,MOTEUS_MODE_POSITION,0,0);assert(j->holding);
    assert(qdd_recover(j,173)==MOTION_BUSY); /* Validation cannot release torque. */
    receive(j,184,MOTEUS_MODE_STOPPED,0,0);
    assert(!j->holding&&qdd_recover(j,184)==MOTION_OK);qdd_joint_destroy(j);
}
/* Protocol batch contract, without assuming autonomous controller recovery:
 * a complete mode departure can arrive before tick consumes any response. */
static void test_mode_history_before_first_tick(void)
{
    FDCAN_HandleTypeDef bus={0};QDDJoint_t *j=active(&bus,QDD_STOP_COAST,.25f);
    unsigned sent=transmissions;uint32_t consumed=j->consumed_rx;
    publish(j,101,MOTEUS_MODE_POSITION,0,0);
    publish(j,101,MOTEUS_MODE_STOPPED,0,0);
    publish(j,101,MOTEUS_MODE_POSITION,0,0);
    assert(transmissions==sent&&j->consumed_rx==consumed);
    readonly_check(j,101,MOTION_DEVICE_FAULT,MOTION_DEVICE_FAULT);
    qdd_tick(j,101);assert(j->fault==MOTION_DEVICE_FAULT&&!j->is_busy);
    stopped_cleanup(j,102);
}
static void test_passive_exact_motor_bounds(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(int direction=-1;direction<=1;direction+=2)for(int endpoint=-1;endpoint<=1;endpoint+=2) {
        QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
        qdd_config_t c=configuration();c.motor_zero_rev=0;c.motor_rev_per_joint_rev=9;c.direction=(int8_t)direction;
        assert(qdd_configure(j,&c)==MOTION_OK);
        receive(j,100,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
        float wire=(float)((double)direction*endpoint*9/6.283185307179586);
        double actual=(double)wire*6.283185307179586/9*direction;
        assert(actual*endpoint>1&&(float)actual==endpoint);
        publish_wire(j,101,MOTEUS_MODE_STOPPED,wire,0);qdd_set_output_feedback(j,(float)endpoint,101,true);
        assert(j->observed_fault==MOTION_OK); /* Passive RX does not apply active bounds. */
        readonly_check(j,101,MOTION_OK,MOTION_INVALID);
        unsigned sent=transmissions;
        assert(qdd_start(j,0,101)==MOTION_INVALID&&transmissions==sent);
        qdd_joint_destroy(j);
    }
}
static void test_idle_hold_exact_motor_drift(void)
{
    FDCAN_HandleTypeDef bus={0};QDDJoint_t *j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);
    qdd_config_t c=configuration();c.motor_zero_rev=0;c.motor_rev_per_joint_rev=3;c.direction=1;
    c.min_rad=-.5f;c.max_rad=.5f;c.position_tolerance_rad=5e-9f;
    assert(qdd_configure(j,&c)==MOTION_OK);
    receive(j,200,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    assert(qdd_start(j,.25f,200)==MOTION_OK);float command=written(MOTEUS_REG_POSITION);
    for(unsigned now=210;now<=240;now+=10) {
        publish_wire(j,now,MOTEUS_MODE_POSITION,command,0);
        qdd_set_output_feedback(j,.25f,now,true);qdd_tick(j,now);
    }
    assert(!j->is_busy&&j->holding&&j->calibrated);
    float offset=nextafterf(command,INFINITY);
    double actual=(double)offset*6.283185307179586/3;
    assert((float)actual==.25f&&fabs(actual-.25)>c.position_tolerance_rad);
    publish_wire(j,241,MOTEUS_MODE_POSITION,offset,0);qdd_set_output_feedback(j,.25f,241,true);
    assert(j->observed_fault==MOTION_OK);
    readonly_check(j,241,MOTION_DEVICE_FAULT,MOTION_DEVICE_FAULT);
    qdd_tick(j,241);assert(j->fault==MOTION_DEVICE_FAULT);
    stopped_cleanup(j,242);
}
static void publish_velocity(QDDJoint_t *j,uint32_t now,uint8_t mode,float velocity)
{
    ticks=now;uint8_t bytes[64];FDCAN_RxHeaderTypeDef h={.Identifier=(uint32_t)j->motor->id<<8};
    float rev=j->config.motor_zero_rev;
    size_t n=sample(bytes,mode,rev,velocity,0);moteus_process_rx(&h,bytes,(uint32_t)n);
    qdd_set_output_feedback(j,0,now,true);qdd_tick(j,now);
}
static void test_persistent_stop_obligation(void)
{
    FDCAN_HandleTypeDef bus={0};
    for(unsigned policy=QDD_STOP_COAST;policy<=QDD_STOP_HOLD;++policy){
        QDDJoint_t*j=active(&bus,(qdd_stop_policy_t)policy,.25f);
        assert(j->stop_required);receive(j,101,MOTEUS_MODE_POSITION,0,0);
        tx_result=HAL_ERROR;receive(j,110,MOTEUS_MODE_POSITION,0,0);
        assert(j->fault==MOTION_COMM&&!j->holding&&!j->is_busy&&!j->stop_pending&&j->stop_required);
        unsigned sent=transmissions;
        assert(qdd_configure(j,&j->config)==MOTION_BUSY);qdd_joint_destroy(j);assert(j->allocated);
        qdd_set_reference_valid(j,true);assert(!j->calibrated&&transmissions==sent);
        tx_result=HAL_OK;assert(qdd_stop(j,112)==MOTION_OK&&transmissions==sent+1&&j->stop_pending);
        unsigned expected=policy==QDD_STOP_COAST?MOTEUS_MODE_STOPPED:policy==QDD_STOP_BRAKE?MOTEUS_MODE_BRAKE:MOTEUS_MODE_POSITION;
        assert(written(MOTEUS_REG_MODE)==expected);
        sent=transmissions;assert(qdd_stop(j,113)==MOTION_OK&&transmissions==sent&&j->stop_started_ms==112);
        publish_velocity(j,114,(uint8_t)expected,.1f);
        assert(j->stop_acknowledged&&!j->stop_pending&&j->stop_required&&!qdd_stop_confirmed(j,114));
        /* An acknowledged mode while still moving is not completed evidence. */
        assert(qdd_stop(j,115)==MOTION_OK&&transmissions==sent+1&&j->stop_pending&&j->stop_required);
        publish_velocity(j,116,(uint8_t)expected,0);
        assert(qdd_stop_confirmed(j,116)&&j->stop_required==(policy==QDD_STOP_HOLD));
        receive(j,127,MOTEUS_MODE_STOPPED,0,0);assert(qdd_recover(j,127)==MOTION_OK);
        sent=transmissions;assert(qdd_stop(j,128)==MOTION_OK&&transmissions==sent&&!j->stop_required);
        qdd_joint_destroy(j);
    }
    QDDJoint_t*j=active(&bus,QDD_STOP_COAST,.25f);receive(j,101,MOTEUS_MODE_POSITION,0,0);
    assert(qdd_stop(j,102)==MOTION_OK);receive(j,161,MOTEUS_MODE_POSITION,0,0);
    receive(j,162,MOTEUS_MODE_POSITION,0,0);
    assert(!j->stop_pending&&!j->holding&&!j->is_busy&&j->fault==MOTION_TIMEOUT&&j->stop_required);
    unsigned sent=transmissions;assert(qdd_stop(j,163)==MOTION_OK&&transmissions==sent+1&&j->stop_pending);
    receive(j,164,MOTEUS_MODE_STOPPED,0,0);assert(!j->stop_required&&qdd_stop_confirmed(j,164));
    assert(qdd_recover(j,164)==MOTION_OK);qdd_joint_destroy(j);

    j=active(&bus,QDD_STOP_HOLD,.25f);receive(j,101,MOTEUS_MODE_POSITION,0,0);
    tx_result=HAL_ERROR;assert(qdd_stop(j,102)==MOTION_COMM&&j->stop_required);tx_result=HAL_OK;
    publish_velocity(j,103,MOTEUS_MODE_STOPPED,.1f);sent=transmissions;
    assert(qdd_stop(j,103)==MOTION_DEVICE_FAULT&&transmissions==sent&&!j->holding&&j->stop_required);
    assert(qdd_recover(j,103)==MOTION_BUSY); /* mode-only external recovery is insufficient */
    publish_velocity(j,104,MOTEUS_MODE_STOPPED,0);j->output_valid=false;
    assert(qdd_recover(j,104)==MOTION_BUSY&&j->stop_required);
    j->output_valid=true;j->output_velocity_rad_s=.1f;
    assert(qdd_recover(j,104)==MOTION_BUSY&&j->stop_required);
    receive(j,105,MOTEUS_MODE_STOPPED,0,0);
    assert(qdd_recover(j,105)==MOTION_OK&&!j->stop_required&&!j->calibrated);qdd_joint_destroy(j);

    /* Accepted POSITION owns a stop even before a later motor frame exists.
     * Conversely a rejected first POSITION never owns a passive motor. */
    j=active(&bus,QDD_STOP_COAST,0);tx_result=HAL_ERROR;
    assert(qdd_stop(j,100)==MOTION_COMM&&j->stop_required);
    assert(qdd_recover(j,100)!=MOTION_OK&&j->stop_required);tx_result=HAL_OK;
    receive(j,101,MOTEUS_MODE_STOPPED,0,0);assert(qdd_recover(j,101)==MOTION_OK);qdd_joint_destroy(j);
    j=qdd_joint_init(&bus,1,NULL,0,NULL,0,0);qdd_config_t c=configuration();
    assert(qdd_configure(j,&c)==MOTION_OK);receive(j,200,MOTEUS_MODE_STOPPED,0,0);qdd_set_reference_valid(j,true);
    tx_result=HAL_ERROR;assert(qdd_start(j,0,200)==MOTION_COMM&&!j->stop_required);
    tx_result=HAL_OK;assert(qdd_recover(j,200)==MOTION_OK);qdd_joint_destroy(j);
}
static void test_stop_proof_predicates(void)
{
    FDCAN_HandleTypeDef bus={0};QDDJoint_t*j=active(&bus,QDD_STOP_COAST,.25f);
    receive(j,101,MOTEUS_MODE_POSITION,0,0);assert(qdd_stop(j,102)==MOTION_OK);
    receive(j,103,MOTEUS_MODE_STOPPED,0,0);assert(qdd_stop_confirmed(j,103)&&!j->stop_required);
    QDDJoint_t saved; moteus_motor_t motor;memcpy(&saved,j,sizeof saved);memcpy(&motor,j->motor,sizeof motor);
    unsigned sent=transmissions;
#define BAD_STOP(change) do { change; QDDJoint_t before; moteus_motor_t mb; memcpy(&before,j,sizeof before); memcpy(&mb,j->motor,sizeof mb); assert(!qdd_stop_confirmed(j,103)); assert(memcmp(j,&before,sizeof before)==0&&memcmp(j->motor,&mb,sizeof mb)==0&&transmissions==sent); memcpy(j,&saved,sizeof saved); memcpy(j->motor,&motor,sizeof motor); } while(0)
    BAD_STOP(j->stop_acknowledged=false);
    BAD_STOP(j->motor->last_error=MOTEUS_ERR_INVALID_FRAME);
    BAD_STOP(j->motor->result.valid_fields=0);
    BAD_STOP(j->motor->result.mode=MOTEUS_MODE_POSITION);
    BAD_STOP(j->motor->result.fault=1);
    BAD_STOP(j->motor->result.position=NAN);
    BAD_STOP(j->motor->result.velocity=NAN);
    BAD_STOP(j->motor->result.velocity=.1f);
    BAD_STOP(j->motor->last_rx_ms=103-j->config.feedback_timeout_ms);
    BAD_STOP(j->output_valid=false);
    BAD_STOP(j->output_rad=NAN);
    BAD_STOP(j->output_velocity_rad_s=NAN);
    BAD_STOP(j->output_velocity_rad_s=.1f);
    BAD_STOP(j->output_ms=103-j->config.feedback_timeout_ms);
    BAD_STOP(j->motor->registered=false);
#undef BAD_STOP
    assert(qdd_stop_confirmed(j,103)&&transmissions==sent);
    assert(memcmp(j,&saved,sizeof saved)==0&&memcmp(j->motor,&motor,sizeof motor)==0);
    assert(qdd_recover(j,103)==MOTION_OK);qdd_joint_destroy(j);
    j=active(&bus,QDD_STOP_HOLD,0);receive(j,101,MOTEUS_MODE_POSITION,0,102);
    assert(qdd_stop(j,102)==MOTION_OK);receive(j,103,MOTEUS_MODE_POSITION,0,102);
    assert(qdd_stop_confirmed(j,103)&&j->stop_required);
    j->output_velocity_rad_s=.1f;assert(!qdd_stop_confirmed(j,103));j->output_velocity_rad_s=0;
    j->motor->result.velocity=.1f;assert(!qdd_stop_confirmed(j,103));j->motor->result.velocity=0;
    j->motor->result.fault=100;assert(!qdd_stop_confirmed(j,103));j->motor->result.fault=102;
    j->motor->result.mode=MOTEUS_MODE_BRAKE;assert(!qdd_stop_confirmed(j,103));
    j->motor->result.mode=MOTEUS_MODE_POSITION;assert(qdd_stop_confirmed(j,103));
    /* Loss and later restoration of POSITION cannot retire HOLD ownership. */
    qdd_tick(j,164);assert(!j->holding&&j->stop_required);
    receive(j,165,MOTEUS_MODE_POSITION,0,0);assert(j->stop_required&&qdd_stop_confirmed(j,165));
    receive(j,166,MOTEUS_MODE_STOPPED,0,0);assert(qdd_recover(j,166)==MOTION_OK&&!j->stop_required);
    qdd_joint_destroy(j);
}

int main(void) { test_protocol(); test_joint(); test_rx_order_stop_and_conversion(); test_commanded_torque_limit(); test_endpoint_wire_roundtrip(); test_feedback_precision(); test_batched_limit_observation(); test_batched_modes_and_recovery(); test_distinct_output_sample_settling(); test_passive_validation(); test_startup_and_settling_validation(); test_active_fault_validation(); test_idle_hold_drift_validation(); test_idle_hold_freshness_boundary(); test_stop_hold_validation(); test_mode_history_before_first_tick(); test_passive_exact_motor_bounds(); test_idle_hold_exact_motor_drift(); test_persistent_stop_obligation(); test_stop_proof_predicates(); puts("QDD/protocol tests passed"); return 0; }
