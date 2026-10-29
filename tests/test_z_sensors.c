#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "end_effector.h"
#include "as5048a.h"
#include "tmc2240_port.h"
#include "main.h"
#include "TMC2240.h"
TIM_TypeDef test_tim1;
RCC_TypeDef test_rcc;
GPIO_TypeDef test_gpio;
static uint32_t tick_ms, writes, starts, spi_frames;
static int spi_failure;
static uint32_t spi_fail_at;
static int ignored_write_reg = -1;
static bool gstat_clear_stuck;
static uint32_t gstat_on_config_write, drvstatus_after_clear;
static uint32_t registers[128];
static uint8_t pending_tmc;
static uint16_t pending_as, as_angle=8192, as_diag=0x100;
static uint16_t as_error_latch, pending_as_errors;
static bool pending_as_ef, corrupt_as_clear;
static bool corrupt_as;
uint32_t HAL_RCC_GetPCLK2Freq(void) {return 170000000;}
uint32_t HAL_GetTick(void) {return tick_ms;}
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t n,GPIO_PinState s) {writes++; if(s) p->odr|=n;else p->odr&=~n;}
void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *g) {(void)p;(void)g;}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p,uint16_t n) {return p->idr&n?GPIO_PIN_SET:GPIO_PIN_RESET;}
int HAL_SPI_GetState(SPI_HandleTypeDef *s) {(void)s;return HAL_SPI_STATE_READY;}
static uint16_t parity_word(uint16_t n) {return as5048a_even_parity(n)?n:n|0x8000;}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *s,uint8_t *tx,uint8_t *rx,uint16_t n,uint32_t timeout) {
    assert(timeout == 2); spi_frames++;
    if (spi_failure || spi_frames == spi_fail_at) return HAL_TIMEOUT;
    if (s->Init.DataSize==SPI_DATASIZE_8BIT) {
        assert(n==5); uint32_t value=registers[pending_tmc];
        uint8_t r=tx[0]&0x7f;
        if(tx[0]&0x80) {
            uint32_t v=((uint32_t)tx[1]<<24)|((uint32_t)tx[2]<<16)|((uint32_t)tx[3]<<8)|tx[4];
            if ((int)r != ignored_write_reg) {
                if(r==TMC2240_GSTAT) {
                    if(!gstat_clear_stuck) registers[r]&=~v;
                    registers[TMC2240_DRVSTATUS]|=drvstatus_after_clear;
                }
                else registers[r]=v;
                if(r==TMC2240_GCONF) registers[TMC2240_GSTAT]|=gstat_on_config_write;
            }
        }
        pending_tmc=r;
        rx[0]=0;rx[1]=value>>24;rx[2]=value>>16;rx[3]=value>>8;rx[4]=value;
    } else {
        assert(n==1);
        uint16_t out=pending_as==0x3fff?as_angle:pending_as==0x3ffd?as_diag:
                     pending_as==1?pending_as_errors:0;
        if(pending_as_ef) out|=0x4000;
        out=parity_word(out); if(corrupt_as||(corrupt_as_clear&&pending_as==1)) out^=0x8000;
        pending_as=(*(uint16_t *)tx)&0x3fff;
        pending_as_ef=as_error_latch!=0;pending_as_errors=as_error_latch;
        /* The clear-error response retains EF; the following response clears it. */
        if(pending_as==1) as_error_latch=0;
        *(uint16_t *)rx=out;
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *h,uint32_t c) {(void)c;h->Instance->CR1&=~TIM_CR1_CEN;h->Instance->BDTR&=~TIM_BDTR_MOE;return HAL_OK;}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h,uint32_t c) {(void)c;starts++;h->Instance->CR1|=TIM_CR1_CEN;h->Instance->BDTR|=TIM_BDTR_MOE;return HAL_OK;}
HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *h,uint32_t e) {(void)e;h->Instance->SR|=TIM_FLAG_UPDATE;return HAL_OK;}
static void advance(EndEffector_t *ef,uint32_t now) {
    tick_ms=now;uint32_t frames=spi_frames;
    (void)end_effector_tick(ef,now);
    assert(spi_frames==frames); /* Fast pulse/homing tick must never perform bus I/O. */
}
static void validation_unchanged(EndEffector_t *ef,uint32_t now,motion_result_t expected) {
    EndEffector_t before;memcpy(&before,ef,sizeof before);
    TIM_TypeDef timer_before;memcpy(&timer_before,&test_tim1,sizeof timer_before);
    GPIO_TypeDef gpio_before;memcpy(&gpio_before,&test_gpio,sizeof gpio_before);
    const uint32_t old_writes=writes,old_starts=starts,old_frames=spi_frames,old_tick=tick_ms;
    for(unsigned repeat=0;repeat<3;repeat++)assert(end_effector_validate_active(ef,now)==expected);
    assert(memcmp(&before,ef,sizeof before)==0);
    assert(memcmp(&timer_before,&test_tim1,sizeof timer_before)==0);
    assert(memcmp(&gpio_before,&test_gpio,sizeof gpio_before)==0);
    assert(writes==old_writes&&starts==old_starts&&spi_frames==old_frames&&tick_ms==old_tick);
}
static void test_active_validation(void) {
    assert(end_effector_validate_active(NULL,0)==MOTION_INVALID);
    EndEffector_t ef={.result=MOTION_NOT_CONFIGURED};
    validation_unchanged(&ef,UINT32_MAX,MOTION_OK); /* Passive diagnostics need no Z preparation. */
    ef.enabled=true;ef.result=MOTION_COMM;
    validation_unchanged(&ef,UINT32_MAX,MOTION_COMM);
    ef.result=MOTION_UNHOMED;validation_unchanged(&ef,UINT32_MAX,MOTION_OK);
    ef.driver_ready=true;ef.last_driver_check_ms=100;
    validation_unchanged(&ef,100+EF_DRIVER_MAX_AGE_MS,MOTION_OK);
    validation_unchanged(&ef,101+EF_DRIVER_MAX_AGE_MS,MOTION_STALE);
    ef.result=MOTION_CANCELLED;
    validation_unchanged(&ef,100+EF_DRIVER_MAX_AGE_MS,MOTION_OK);
    validation_unchanged(&ef,101+EF_DRIVER_MAX_AGE_MS,MOTION_STALE);
    ef.result=MOTION_DEVICE_FAULT;
    validation_unchanged(&ef,100,MOTION_DEVICE_FAULT);
    ef.result=MOTION_UNHOMED;
    ef.last_driver_check_ms=UINT32_MAX-10;
    validation_unchanged(&ef,(uint32_t)(ef.last_driver_check_ms+EF_DRIVER_MAX_AGE_MS),MOTION_OK);
    validation_unchanged(&ef,(uint32_t)(ef.last_driver_check_ms+EF_DRIVER_MAX_AGE_MS+1),MOTION_STALE);
    const ef_phase_t phases[]={EF_SETUP,EF_MOVING,EF_HOME_SETUP,EF_HOMING,EF_HOME_DEBOUNCE};
    for(unsigned i=0;i<sizeof phases/sizeof phases[0];i++) {
        ef.phase=phases[i];ef.result=MOTION_BUSY;ef.start_ms=UINT32_MAX-5;
        ef.config.move_timeout_ms=10;ef.config.home_timeout_ms=12;
        const uint32_t limit=ef.phase>=EF_HOME_SETUP?12:10;
        uint32_t boundary=(uint32_t)(ef.start_ms+limit);ef.last_driver_check_ms=boundary-1;
        validation_unchanged(&ef,boundary-1,MOTION_OK);
        validation_unchanged(&ef,boundary,MOTION_TIMEOUT);
        ef.result=MOTION_COMM;validation_unchanged(&ef,boundary,MOTION_COMM);
    }
    ef.enabled=false;ef.phase=EF_IDLE;ef.result=MOTION_NOT_CONFIGURED;
    validation_unchanged(&ef,1000,MOTION_OK);
}
static void finish_burst(void) {test_tim1.CR1&=~TIM_CR1_CEN;test_tim1.SR|=TIM_FLAG_UPDATE;}
static void absolute_half_step_repeat(SPI_HandleTypeDef *spi,TIM_HandleTypeDef *tim,ef_config_t c) {
    c.home_mm=40;c.steps_per_mm=1;
    for(int direction=-1;direction<=1;direction+=2) {
        EndEffector_t e={.spi_bus=spi,.htim=tim,.step_ch=TIM_CHANNEL_1};
        memset(&test_tim1,0,sizeof(test_tim1));test_gpio.idr=0;tick_ms=2000000;
        assert(end_effector_configure(&e,&c)==MOTION_OK);
        assert(end_effector_prepare_driver(&e)==MOTION_OK);
        assert(end_effector_home(&e,tick_ms)==MOTION_OK);
        advance(&e,2000002);test_gpio.idr=J2_HALL_Pin;
        advance(&e,2000003);advance(&e,2000008);test_gpio.idr=0;
        const float target=c.home_mm+direction*.5f;
        assert(end_effector_start_z(&e,target,2000008)==MOTION_OK);
        advance(&e,2000010);finish_burst();advance(&e,2000011);
        assert(e.position_steps==direction);
        const uint32_t old_starts=starts,old_writes=writes;
        for(unsigned repeat=0;repeat<8;repeat++) {
            assert(end_effector_start_z(&e,target,2000011)==MOTION_OK);
            assert(e.phase==EF_IDLE&&e.position_steps==direction);
            assert(starts==old_starts&&writes==old_writes);
        }
    }
}
static void canonical_z_history(SPI_HandleTypeDef *spi,TIM_HandleTypeDef *tim,ef_config_t c) {
    /* 64,000 one-step absolute targets used to accumulate float error. The
     * return to home then commanded 31 steps beyond the lower software limit. */
    for(unsigned reverse=0;reverse<2;reverse++) {
        EndEffector_t e={.spi_bus=spi,.htim=tim,.step_ch=TIM_CHANNEL_1};
        memset(&test_tim1,0,sizeof(test_tim1));test_gpio.idr=0;
        registers[TMC2240_GSTAT]=registers[TMC2240_DRVSTATUS]=0;
        registers[TMC2240_IOIN]=0x40000000;
        c.home_mm=reverse?80:0;c.home_direction=reverse?1:-1;tick_ms=1000000;
        assert(end_effector_configure(&e,&c)==MOTION_OK);
        assert(end_effector_prepare_driver(&e)==MOTION_OK);
        assert(end_effector_home(&e,tick_ms)==MOTION_OK);
        advance(&e,1000002);test_gpio.idr=J2_HALL_Pin;
        advance(&e,1000003);advance(&e,1000008);test_gpio.idr=0;
        assert(e.position_valid&&e.position_steps==0);
        uint32_t now=1000008;
        for(int64_t n=1;n<=64000;n++) {
            float target=reverse?80-(float)n/800:(float)n/800;
            assert(end_effector_start_z(&e,target,now)==MOTION_OK);
            assert(e.pulses==1&&e.position_steps==(reverse?1-n:n-1));
            advance(&e,now+2);assert(e.position_steps==(reverse?1-n:n-1));
            finish_burst();advance(&e,now+3);
            assert(e.result==MOTION_OK&&e.position_steps==(reverse?-n:n));
            assert(fabs((double)e.absolute_height-((double)c.home_mm+(double)e.position_steps/800))<0.00001);
            now+=3;(void)end_effector_service_driver(&e,now);
        }
        /* Display rounding/corruption must never become motion state. */
        e.absolute_height=INFINITY;
        assert(end_effector_start_z(&e,c.home_mm,now)==MOTION_OK&&e.pulses==64000);
        assert(e.pending_steps==0&&e.position_steps==(reverse?-64000:64000));
        advance(&e,now+2);
        for(uint32_t dt=10;dt<64002;dt+=10) {
            advance(&e,now+dt);(void)end_effector_service_driver(&e,now+dt);
            assert(e.phase==EF_MOVING);
        }
        finish_burst();advance(&e,now+64002);
        assert(e.result==MOTION_OK&&e.position_steps==0&&e.absolute_height==c.home_mm);
    }
    /* Exact-integer range and narrowing boundaries, independent of mechanics. */
    ef_z_plan_t plan;c.min_mm=-1;c.max_mm=1;c.home_mm=0;c.steps_per_mm=0x1p52f;
    assert(ef_position_config_valid(&c));
    assert(ef_plan_z(&c,INT64_C(4503599627370495),1,&plan)==MOTION_OK&&plan.pulses==1);
    assert(plan.target_steps==INT64_C(4503599627370496));
    assert(ef_plan_z(&c,-INT64_C(4503599627370495),-1,&plan)==MOTION_OK&&plan.pulses==1);
    assert(plan.target_steps==-INT64_C(4503599627370496));
    assert(ef_plan_z(&c,INT64_MAX,0,&plan)==MOTION_INVALID);
    assert(ef_plan_z(&c,INT64_MIN,0,&plan)==MOTION_INVALID);
    c.steps_per_mm=0x1p53f;assert(!ef_position_config_valid(&c));
    assert(ef_plan_z(&c,0,0,&plan)==MOTION_INVALID);
}
int main(void) {
    SPI_HandleTypeDef spi3={.Init={8,1,1,0}},spi2={.Init={16,0,1,0}};
    TIM_HandleTypeDef tim={.Instance=TIM1,.Init={.Prescaler=169}};
    uint32_t count=99;
    assert(!ef_distance_to_steps(NAN,800,&count));
    assert(!ef_distance_to_steps(INFINITY,800,&count));
    assert(!ef_distance_to_steps(1,0,&count));
    assert(!ef_distance_to_steps(1,NAN,&count));
    assert(ef_distance_to_steps(0,800,&count)&&count==0);
    assert(ef_distance_to_steps(-1,800,&count)&&count==800);
    assert(ef_distance_to_steps(65536,1,&count)&&count==65536);
    assert(!ef_distance_to_steps(65537,1,&count));
    assert(ef_distance_to_steps(.49f,1,&count)&&count==0);
    assert(ef_distance_to_steps(.5f,1,&count)&&count==1);
    EndEffector_t *ef=end_effector_init(&spi3,&tim,TIM_CHANNEL_1);
    assert(ef&&writes==0&&spi_frames==0&&starts==0&&!ef->position_valid&&isnan(ef->absolute_height));
    assert(!end_effector_init(&spi3,&tim,TIM_CHANNEL_1));
    assert(end_effector_preflight(ef,1)==MOTION_NOT_CONFIGURED);
    assert(end_effector_set_magnet(ef,true)==MOTION_NOT_CONFIGURED&&writes==0);
    ef_config_t c={0};
    assert(end_effector_configure(ef,&c)==MOTION_NOT_CONFIGURED);
    /* Synthetic fixture values, not project hardware configuration. */
    c=(ef_config_t){.valid=true,.homing_valid=true,.tmc_valid=true,.stop_hold_confirmed=true,
        .steps_per_mm=800,.min_mm=0,.max_mm=80,.timer_tick_hz=1000000,.pulse_hz=1000,.move_timeout_ms=100000,
        .positive_dir_level=GPIO_PIN_SET,.enable_active_level=GPIO_PIN_RESET,.home_mm=0,.home_search_mm=50,
        .home_direction=-1,.hall_active_level=GPIO_PIN_SET,.home_pulse_hz=500,.home_timeout_ms=100000,
        .hall_debounce_ms=5,.tmc_global_scaler=148,.tmc_ihold_irun=0x1f1f,.tmc_chopconf=0x04000005};
    assert(end_effector_configure(ef,&c)==MOTION_OK);
    assert(test_gpio.odr&STEP_J2_EN_Pin);
    assert(!ef->enabled&&!ef->position_valid);
    registers[TMC2240_IOIN]=0x40000000;
    /* Configuration alone is not a completed driver register/readback proof. */
    const uint32_t home_unready_writes=writes,home_unready_frames=spi_frames;
    assert(end_effector_home(ef,0)==MOTION_NOT_CONFIGURED);
    assert(writes==home_unready_writes&&spi_frames==home_unready_frames&&starts==0);
    assert(!ef->enabled&&ef->phase==EF_IDLE&&!(test_tim1.CR1&TIM_CR1_CEN));
    /* TMC2240 Rev 2 GSTAT reset value: reset, uv_cp, register_reset, vm_uvlo. */
    registers[TMC2240_GSTAT]=0x1d;
    assert(end_effector_prepare_driver(ef)==MOTION_OK&&!ef->enabled);
    assert(registers[TMC2240_GSTAT]==0&&ef->driver_ready&&starts==0);
    assert(end_effector_preflight(ef,1)==MOTION_UNHOMED);
    test_gpio.idr=J2_HALL_Pin;
    assert(end_effector_home(ef,0)==MOTION_DEVICE_FAULT&&starts==0);
    assert(!ef->position_valid&&ef->result==MOTION_DEVICE_FAULT);
    assert(end_effector_recover(ef)==MOTION_OK);
    test_gpio.idr=0;
    assert(end_effector_home(ef,0)==MOTION_OK);
    assert(!(test_gpio.odr&DIR_J2_Pin));
    advance(ef,1);assert(starts==0&&ef->phase==EF_HOME_SETUP);
    advance(ef,2);assert(starts==1&&test_tim1.RCR==39999&&ef->phase==EF_HOMING);
    test_gpio.idr=J2_HALL_Pin;advance(ef,3);
    assert(!(test_tim1.CR1&TIM_CR1_CEN)&&!ef->position_valid);
    advance(ef,8);assert(ef->position_valid&&ef->absolute_height==0&&ef->result==MOTION_OK);
    uint32_t prev_starts=starts;
    assert(end_effector_start_z(ef,0,8)==MOTION_OK&&starts==prev_starts);
    assert(end_effector_start_z(ef,0.0001f,8)==MOTION_OK&&starts==prev_starts&&ef->absolute_height==0);
    assert(end_effector_preflight(ef,NAN)==MOTION_INVALID);
    assert(end_effector_preflight(ef,-1)==MOTION_INVALID);
    assert(end_effector_preflight(ef,81)==MOTION_INVALID);
    assert(end_effector_start_z(ef,1,8)==MOTION_OK);
    assert(end_effector_start_z(ef,2,8)==MOTION_BUSY);
    advance(ef,9);assert(ef->phase==EF_SETUP&&starts==prev_starts);
    advance(ef,10);assert(test_tim1.RCR==799&&test_gpio.odr&DIR_J2_Pin);
    finish_burst();advance(ef,11);assert(ef->absolute_height==1&&ef->result==MOTION_OK);
    assert(end_effector_start_z(ef,0,11)==MOTION_OK);
    advance(ef,13);assert(!(test_gpio.odr&DIR_J2_Pin));
    finish_burst();advance(ef,14);assert(ef->absolute_height==0);
    /* Exercise the actual TIM1 register path at both RCR boundaries. */
    EndEffector_t boundary=*ef;
    boundary.config.steps_per_mm=1024;boundary.config.max_mm=64;
    assert(end_effector_start_z(&boundary,64,14)==MOTION_OK);
    advance(&boundary,16);assert(test_tim1.RCR==65535);
    finish_burst();advance(&boundary,17);assert(boundary.absolute_height==64);
    boundary.absolute_height=0;boundary.position_steps=0;
    assert(end_effector_start_z(&boundary,1.0f/1024,17)==MOTION_OK);
    advance(&boundary,19);assert(test_tim1.RCR==0);
    finish_burst();advance(&boundary,20);assert(boundary.absolute_height==1.0f/1024);
    assert(end_effector_configure_magnet(ef,true,GPIO_PIN_SET)==MOTION_OK);
    assert(end_effector_set_magnet(ef,true)==MOTION_OK);
    assert(end_effector_stop(ef,MOTION_TIMEOUT)==MOTION_TIMEOUT);
    assert(ef->magnet_on&&ef->enabled&&!ef->position_valid&&(test_gpio.odr&ELECTRO_MAGNET_TOGGLE_Pin));
    assert(end_effector_recover(ef)==MOTION_OK&&ef->result==MOTION_UNHOMED);
    test_gpio.idr=0;assert(end_effector_home(ef,20)==MOTION_OK);advance(ef,22);
    test_gpio.idr=J2_HALL_Pin;advance(ef,23);test_gpio.idr=0;advance(ef,24);
    assert(ef->result==MOTION_DEVICE_FAULT&&!ef->position_valid);
    assert(end_effector_recover(ef)==MOTION_OK);
    assert(end_effector_home(ef,30)==MOTION_OK);advance(ef,32);finish_burst();advance(ef,33);
    assert(ef->result==MOTION_TIMEOUT&&!ef->position_valid);
    assert(end_effector_recover(ef)==MOTION_OK);
    assert(end_effector_home(ef,40)==MOTION_OK);advance(ef,42);spi_failure=1;advance(ef,61);
    assert(end_effector_service_driver(ef,61)==MOTION_COMM);
    assert(ef->result==MOTION_COMM&&!ef->position_valid&&!(test_tim1.CR1&TIM_CR1_CEN));spi_failure=0;
    assert(end_effector_recover(ef)==MOTION_OK);
    assert(end_effector_service_driver(ef,UINT32_MAX-10)==MOTION_UNHOMED);
    assert(end_effector_home(ef,UINT32_MAX-10)==MOTION_OK);advance(ef,UINT32_MAX-8);
    advance(ef,100000);assert(ef->result==MOTION_TIMEOUT);
    boundary=*ef;boundary.result=MOTION_OK;boundary.position_valid=true;boundary.absolute_height=0;
    boundary.last_driver_check_ms=100000;prev_starts=starts;
    uint32_t previous_frames=spi_frames;
    assert(end_effector_start_z(&boundary,1,100041)==MOTION_STALE&&starts==prev_starts&&!boundary.position_valid);
    assert(spi_frames==previous_frames); /* Command acceptance never adds a SPI job. */
    boundary=*ef;boundary.result=MOTION_OK;boundary.position_valid=true;boundary.absolute_height=0;
    boundary.last_driver_check_ms=100000;boundary.enabled=true;
    advance(&boundary,100041);assert(boundary.result==MOTION_STALE&&!boundary.position_valid);
    boundary.result=MOTION_UNHOMED;boundary.enabled=false;boundary.driver_ready=true;
    assert(end_effector_service_driver(&boundary,100042)==MOTION_UNHOMED);
    assert(boundary.last_driver_check_ms==100042); /* Prepared, disabled devices are still serviced. */
    registers[TMC2240_IOIN]=0;
    assert(end_effector_service_driver(&boundary,100062)==MOTION_DEVICE_FAULT&&!boundary.driver_ready);
    assert(end_effector_start_z(&boundary,1,100063)==MOTION_NOT_CONFIGURED&&starts==prev_starts);
    registers[TMC2240_IOIN]=0x40000000;

    /* Preparation is a transaction: any one of its 26 physical frames can
     * fail, including the final status readback, without retaining ready. */
    EndEffector_t retry;
    prev_starts=starts;
    for(unsigned failure=1;failure<=26;failure++) {
        retry=*ef;retry.enabled=false;retry.driver_ready=true;retry.position_valid=true;
        retry.absolute_height=0;retry.result=MOTION_OK;retry.phase=EF_IDLE;
        registers[TMC2240_GSTAT]=0;spi_fail_at=spi_frames+failure;
        assert(end_effector_prepare_driver(&retry)==MOTION_COMM);
        assert(!retry.driver_ready&&!retry.position_valid&&!retry.enabled&&retry.result==MOTION_COMM);
        assert(starts==prev_starts&&retry.magnet_on);
    }
    spi_fail_at=0;
    retry=*ef;retry.enabled=false;retry.phase=EF_IDLE;
    registers[TMC2240_GSTAT]=0x1d;gstat_clear_stuck=true;
    assert(end_effector_prepare_driver(&retry)==MOTION_DEVICE_FAULT&&!retry.driver_ready);
    gstat_clear_stuck=false;
    assert(end_effector_prepare_driver(&retry)==MOTION_OK&&retry.driver_ready&&registers[TMC2240_GSTAT]==0);
    /* New reset/undervoltage evidence during configuration cannot be erased
     * by startup acknowledgement after the register proof. */
    const uint32_t startup_bits[]={1,4,8,16};
    for(unsigned i=0;i<sizeof(startup_bits)/sizeof(startup_bits[0]);++i) {
        gstat_on_config_write=startup_bits[i];
        assert(end_effector_prepare_driver(&retry)==MOTION_DEVICE_FAULT&&!retry.driver_ready);
        assert(registers[TMC2240_GSTAT]==startup_bits[i]&&!retry.enabled&&starts==prev_starts);
        gstat_on_config_write=0;
        assert(end_effector_prepare_driver(&retry)==MOTION_OK&&registers[TMC2240_GSTAT]==0);
    }
    /* Critical status appearing after acknowledgement also invalidates ready. */
    drvstatus_after_clear=1U<<25;
    assert(end_effector_prepare_driver(&retry)==MOTION_DEVICE_FAULT&&!retry.driver_ready);
    drvstatus_after_clear=0;registers[TMC2240_DRVSTATUS]=0;
    const uint32_t rejected_flags[]={2,0x20,UINT32_MAX};
    for(unsigned i=0;i<sizeof(rejected_flags)/sizeof(rejected_flags[0]);++i) {
        registers[TMC2240_GSTAT]=rejected_flags[i];
        assert(end_effector_prepare_driver(&retry)==MOTION_DEVICE_FAULT&&!retry.driver_ready);
        assert(registers[TMC2240_GSTAT]==rejected_flags[i]);
    }
    registers[TMC2240_GSTAT]=0;
    /* Operational health checks must never acknowledge startup-history bits. */
    for(unsigned i=0;i<sizeof(startup_bits)/sizeof(startup_bits[0]);++i) {
        assert(end_effector_prepare_driver(&retry)==MOTION_OK);
        registers[TMC2240_GSTAT]=startup_bits[i];
        retry.position_valid=true;retry.absolute_height=1;retry.result=MOTION_OK;
        assert(end_effector_service_driver(&retry,tick_ms+EF_DRIVER_POLL_MS)==MOTION_DEVICE_FAULT);
        assert(!retry.driver_ready&&!retry.position_valid&&retry.magnet_on&&starts==prev_starts);
        assert(registers[TMC2240_GSTAT]==startup_bits[i]);
    }
    assert(end_effector_prepare_driver(&retry)==MOTION_OK);
    registers[TMC2240_GLOBAL_SCALER]=0;ignored_write_reg=TMC2240_GLOBAL_SCALER;
    assert(end_effector_prepare_driver(&retry)==MOTION_COMM&&!retry.driver_ready);
    assert(tmc2240_port_error()==HAL_ERROR);ignored_write_reg=-1;
    assert(end_effector_prepare_driver(&retry)==MOTION_OK);
    for(unsigned failure=1;failure<=6;failure++) {
        retry.position_valid=true;retry.absolute_height=1;retry.result=MOTION_OK;retry.enabled=true;
        spi_fail_at=spi_frames+failure;
        assert(end_effector_recover(&retry)==MOTION_COMM);
        assert(!retry.position_valid&&isnan(retry.absolute_height)&&retry.result==MOTION_COMM);
        assert(retry.enabled&&retry.magnet_on&&!(test_tim1.CR1&TIM_CR1_CEN));
    }
    spi_fail_at=0;retry.enabled=false;
    assert(end_effector_recover(&retry)==MOTION_OK);
    registers[TMC2240_GSTAT]=1;retry.position_valid=true;retry.result=MOTION_OK;
    assert(end_effector_recover(&retry)==MOTION_DEVICE_FAULT&&!retry.driver_ready&&!retry.position_valid);
    registers[TMC2240_GSTAT]=0;

    /* Config limits are checked before enabling or emitting any pulse. */
    ef_config_t invalid=c;invalid.tmc_gconf=1;
    assert(end_effector_configure(&retry,&invalid)==MOTION_INVALID&&!retry.configured&&!retry.driver_ready);
    invalid=c;invalid.tmc_chopconf|=0x2000;
    assert(end_effector_configure(&retry,&invalid)==MOTION_INVALID);
    tim.Init.Prescaler=UINT32_MAX;
    assert(end_effector_configure(&retry,&c)==MOTION_INVALID);tim.Init.Prescaler=169;
    invalid=c;invalid.home_search_mm=.0008f;
    assert(end_effector_configure(&retry,&invalid)==MOTION_INVALID); /* Less than one complete step. */
    invalid=c;invalid.timer_tick_hz=170000000;invalid.pulse_hz=85000000;tim.Init.Prescaler=0;
    assert(end_effector_configure(&retry,&invalid)==MOTION_INVALID);tim.Init.Prescaler=169;
    invalid=c;invalid.tmc_chopconf=0x08000005;invalid.pulse_hz=20000;
    assert(end_effector_configure(&retry,&invalid)==MOTION_INVALID); /* Fullstep input maximum. */
    invalid=c;invalid.home_search_mm=.0019f;
    assert(end_effector_configure(&retry,&invalid)==MOTION_OK);
    tick_ms=200000;assert(end_effector_prepare_driver(&retry)==MOTION_OK);
    test_gpio.idr=0;assert(end_effector_home(&retry,tick_ms)==MOTION_OK&&retry.pulses==1);
    assert((double)retry.pulses/retry.config.steps_per_mm<=retry.config.home_search_mm);
    assert(end_effector_stop(&retry,MOTION_TIMEOUT)==MOTION_TIMEOUT);
    uint32_t before=spi_frames;spi3.Init.FirstBit=1;
    assert(end_effector_probe(&retry)==MOTION_COMM&&spi_frames==before);spi3.Init.FirstBit=SPI_FIRSTBIT_MSB;
    assert(!tmc2240_port_read(0x80,&count)&&tmc2240_port_error()==HAL_ERROR);

    uint32_t seed=17;
    for(unsigned i=0;i<20000;i++) {
        seed=seed*1664525U+1013904223U;
        float distance=(float)(seed%200000U)/2000.0f, scale=1.0f+(seed%1000U);
        uint32_t positive,negative;
        bool a=ef_distance_to_steps(distance,scale,&positive);
        bool b=ef_distance_to_steps(-distance,scale,&negative);
        assert(a==b);
        if(a)assert(positive==negative&&positive<=65536&&fabs((double)positive-(double)distance*scale)<=.5);
    }

    for(unsigned i=0;i<65536;i++) {
        unsigned bits=0; for(unsigned j=0;j<16;j++) bits+=(i>>j)&1;
        assert(as5048a_even_parity((uint16_t)i)==!(bits&1));
    }
    assert(as5048a_read_command(0x3fff)==0xffff);
    uint16_t data;assert(as5048a_decode(0x8000,&data)==MOTION_COMM);
    assert(as5048a_decode(0xc000,&data)==MOTION_DEVICE_FAULT);
    as5048a_t sensor;as5048a_init(&sensor,&spi2,&test_gpio,32);
    assert(as5048a_sample(&sensor,100)==MOTION_OK&&sensor.valid&&sensor.raw==8192&&!sensor.mapped_valid);
    as5048a_calibration_t cal={.valid=true,.zero_raw=8192,.direction=1,.zero_joint_rev=0,.min_joint_rev=-.25f,.max_joint_rev=.25f};
    assert(as5048a_configure(&sensor,&cal)==MOTION_OK);
    assert(as5048a_sample(&sensor,101)==MOTION_OK&&sensor.mapped_valid&&sensor.joint_rev==0);
    float rev;assert(as5048a_map(&cal,12288,&rev)==MOTION_OK&&rev==.25f);
    assert(as5048a_map(&cal,0,&rev)==MOTION_INVALID&&isnan(rev));
    cal.zero_raw=0;assert(as5048a_map(&cal,16383,&rev)==MOTION_OK&&rev<0&&rev>-.001f);
    cal.lut_count=3;cal.lut_raw[0]=0;cal.lut_raw[1]=8192;cal.lut_raw[2]=16384;
    cal.lut_correction_rev[1]=.001f;
    assert(as5048a_map(&cal,4096,&rev)==MOTION_INVALID);
    cal.max_joint_rev=.3f;assert(as5048a_map(&cal,4096,&rev)==MOTION_OK&&fabsf(rev-.2505f)<.00001f);
    cal.lut_raw[1]=0;assert(as5048a_map(&cal,4096,&rev)==MOTION_NOT_CONFIGURED);
    corrupt_as=true;assert(as5048a_sample(&sensor,102)==MOTION_COMM&&!sensor.valid&&sensor.sample_ms==101);corrupt_as=false;
    as_diag=0;assert(as5048a_sample(&sensor,103)==MOTION_DEVICE_FAULT&&!sensor.valid);
    as_diag=0x300;assert(as5048a_sample(&sensor,104)==MOTION_DEVICE_FAULT);
    as_diag=0x100;as_angle=0x4000;assert(as5048a_sample(&sensor,105)==MOTION_DEVICE_FAULT);
    spi_failure=1;assert(as5048a_sample(&sensor,106)==MOTION_COMM);spi_failure=0;
    as_angle=8192;
    const uint32_t sample_before_error=sensor.sample_ms,sequence_before_error=sensor.sequence;
    as_error_latch=4;
    assert(as5048a_sample(&sensor,107)==MOTION_DEVICE_FAULT);
    assert(sensor.error_flags==4&&!sensor.valid&&!sensor.mapped_valid&&as_error_latch==0);
    assert(sensor.sample_ms==sample_before_error&&sensor.sequence==sequence_before_error);
    assert(as5048a_sample(&sensor,108)==MOTION_OK&&sensor.valid&&sensor.error_flags==4);
    /* A bad clear-error reply must not overwrite the last trustworthy cause. */
    as_error_latch=2;corrupt_as_clear=true;
    assert(as5048a_sample(&sensor,109)==MOTION_DEVICE_FAULT&&!sensor.valid&&sensor.error_flags==4);
    corrupt_as_clear=false;
    assert(as5048a_sample(&sensor,110)==MOTION_OK);
    as_error_latch=1;spi_fail_at=spi_frames+4;
    assert(as5048a_sample(&sensor,111)==MOTION_DEVICE_FAULT&&!sensor.valid&&sensor.error_flags==4);
    spi_fail_at=0;
    as_angle=100;assert(as5048a_sample(&sensor,112)==MOTION_OK&&sensor.valid);
    spi2.Init.CLKPolarity=1;assert(as5048a_sample(&sensor,113)==MOTION_NOT_CONFIGURED);
    spi2.Init.CLKPolarity=SPI_POLARITY_LOW;
    cal=(as5048a_calibration_t){.valid=true,.zero_raw=4000,.direction=1,.zero_joint_rev=0,
        .min_joint_rev=-.49f,.max_joint_rev=.49f,.lut_count=2};
    cal.lut_raw[1]=16384;cal.lut_correction_rev[0]=cal.lut_correction_rev[1]=1000000;
    for(int direction=-1;direction<=1;direction+=2) {
        cal.direction=(int8_t)direction;
        for(unsigned raw=0;raw<16384;raw++) {
            double expected=direction*((double)raw-cal.zero_raw)/16384;
            expected+=ceil((double)cal.min_joint_rev-expected);
            motion_result_t r=as5048a_map(&cal,(uint16_t)raw,&rev);
            if(expected<=cal.max_joint_rev)assert(r==MOTION_OK&&fabs((double)rev-expected)<1e-7);
            else assert(r==MOTION_INVALID&&isnan(rev));
        }
    }
    rev=1;assert(as5048a_map(&cal,16384,&rev)==MOTION_INVALID&&isnan(rev));
    assert(as5048a_configure(&sensor,&cal)==MOTION_OK);
    cal.zero_joint_rev=1000000;cal.min_joint_rev=999999.75f;cal.max_joint_rev=1000000.25f;
    assert(as5048a_configure(&sensor,&cal)==MOTION_NOT_CONFIGURED&&!sensor.mapped_valid&&!sensor.calibration.valid);
    assert(as5048a_sample(&sensor,114)==MOTION_OK&&!sensor.mapped_valid);
    test_active_validation();
    canonical_z_history(&spi3,&tim,c);
    absolute_half_step_repeat(&spi3,&tim,c);
    puts("Z/TMC/AS5048A tests passed (synthetic HAL only; no hardware verification)");
}
