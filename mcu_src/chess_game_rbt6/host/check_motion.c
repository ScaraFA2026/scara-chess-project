/* Actual PCB state machine, CAN serializer/filter and STEP interrupt code with
 * simulated peers. This checks commands/sequence, not physical following. */
#include "motion_hal.h"
#include <assert.h>
#include <string.h>
#include <math.h>
#include "../Game/qdd_bus.c"
#include "../Game/axes.c"
#include "../Game/motion.c"

GPIO_TypeDef gpio_a,gpio_b,gpio_c;
RCC_TypeDef mock_rcc;
static TIM_TypeDef mock_tim1,mock_tim3;
TIM_HandleTypeDef htim1={&mock_tim1},htim3={&mock_tim3};
FDCAN_HandleTypeDef hfdcan1;
static uint32_t clock_ms,irq_mask,tmc_regs[2][128],edges[2],timer_phase[2];
static uint32_t sent[2],queries[2],moves[2],last_motion[2],init_count;
static uint32_t initial_stop_at[2],seek_count[2];
static float physical[2],reference[2];
static int32_t z_physical;
static bool contact[2],force_pressed,z_stuck,qdd_stuck[2],ready,malformed,wrong_id,tx_bad,freeze_feedback;
static int missing;
static uint8_t reported_mode, reported_fault;
static uint8_t rx_data[64];
static FDCAN_RxHeaderTypeDef rx_header;
static unsigned magnet_on_count,magnet_off_count;

static bool pwm_busy[2];
static bool z_glitch;
static unsigned idx(unsigned id) { assert(id==1 || id==2); return id==2?0U:1U; }
uint32_t HAL_GetTick(void) { return clock_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask=1; }
void __set_PRIMASK(uint32_t m) { irq_mask=m; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 170000000U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 170000000U; }
void HAL_NVIC_SetPriority(IRQn_Type i,uint32_t p,uint32_t s) { (void)i; assert(p==2 && s==0); }
void HAL_NVIC_EnableIRQ(IRQn_Type i) { (void)i; }
static bool driver_enabled(unsigned i)
{ return !(i==0 ? gpio_a.ODR&STEP_J2_EN_Pin : gpio_b.ODR&STEP_EF_EN_Pin); }
static bool dir_high(unsigned i)
{ return !!(i==0 ? gpio_c.ODR&DIR_J2_Pin : gpio_b.ODR&STEP_EF_DIR_Pin); }
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pin,GPIO_PinState value)
{
    if(p==ELECTRO_MAGNET_TOGGLE_GPIO_Port && pin==ELECTRO_MAGNET_TOGGLE_Pin) {
        bool old=(p->ODR&pin)!=0;
        if (old != (bool)value) {
            ArmTransfer *t = &arm.transfers[arm.index];
            ArmPose pose = value ? t->pick : t->place;
            assert(arm.phase == (value ? LOWER_PICK : LOWER_PLACE));
            assert(!axes_z_busy() && !axes_tool_busy());
            assert(z_physical == (int32_t)lroundf(pose.depth*ARM_Z_PULSES_PER_MM));
            assert(fabsf(physical[0]-(arm.zero[0]+pose.j0))<0.000001f);
            assert(fabsf(physical[1]-(arm.zero[1]+pose.j1))<0.000001f);
            assert(axes_tool_steps() == (int32_t)lroundf((value?0:t->rotation)*(ARM_TOOL_PULSES_PER_REV/360.0f)));
            if (value) ++magnet_on_count;
            else ++magnet_off_count;
        }
    }
    if(value) p->ODR|=pin; else p->ODR&=~pin;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p,uint16_t pin)
{
    if(p==J2_HALL_GPIO_Port && pin==J2_HALL_Pin) return z_glitch || (!z_stuck && z_physical<=0) ? GPIO_PIN_RESET:GPIO_PIN_SET;
    if(p==J0_HALL_GPIO_Port && pin==J0_HALL_Pin) return (contact[0]||force_pressed)?GPIO_PIN_RESET:GPIO_PIN_SET;
    assert(p==J1_HALL_GPIO_Port && pin==J1_HALL_Pin);
    return (contact[1]||force_pressed)?GPIO_PIN_RESET:GPIO_PIN_SET;
}
void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *g)
{ (void)p; assert(g->Mode==GPIO_MODE_INPUT && g->Pull==GPIO_PULLUP); }
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *h,TIM_OC_InitTypeDef *p,uint32_t ch)
{
    assert(p->OCMode==TIM_OCMODE_PWM2 && ch==(h==&htim1?TIM_CHANNEL_1:TIM_CHANNEL_2));
    h->Instance->CCR=p->Pulse; return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h,uint32_t ch)
{
    (void)ch; unsigned i=h==&htim1?0U:1U;
    assert(irq_mask && driver_enabled(i) && h->Instance->CNT==0);
    if(pwm_busy[i]) return HAL_ERROR;
    pwm_busy[i]=true;
    timer_phase[i]=0;
    h->Instance->CR1|=TIM_CR1_CEN; return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *h,uint32_t ch)
{ (void)ch; pwm_busy[h==&htim1?0:1]=false; h->Instance->CR1&=~TIM_CR1_CEN; return HAL_OK; }
bool stepper_spi_ok(unsigned i) { assert(i<2); return true; }
void tmc2240_initCache(void) { }
int32_t tmc2240_readRegister(uint16_t i,uint8_t r) { assert(i<2 && !irq_mask); return tmc_regs[i][r]; }
void tmc2240_writeRegister(uint16_t i,uint8_t r,int32_t v) { assert(i<2 && !irq_mask); tmc_regs[i][r]=v; }
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b)
{ (void)h; assert(a==23 && b==0); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef moteus_can_init(FDCAN_HandleTypeDef *h) { (void)h; ++init_count; return HAL_OK; }
void HAL_Delay(uint32_t delay) { clock_ms += delay; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h,uint32_t f) { (void)h;(void)f;return ready; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,uint32_t f,FDCAN_RxHeaderTypeDef *r,uint8_t *d)
{ (void)h;(void)f;assert(ready);*r=rx_header;memcpy(d,rx_data,64);ready=false;return HAL_OK; }
static void wire_reply(unsigned i)
{
    memset(rx_data,MOTEUS_OP_NOP,64); unsigned n=0;
    rx_data[n++]=0x21;rx_data[n++]=0;rx_data[n++]=reported_mode;
    rx_data[n++]=0x2d;rx_data[n++]=1;memcpy(rx_data+n,&physical[i],4);n+=4;
    if(!malformed) { rx_data[n++]=0x21;rx_data[n++]=15;rx_data[n++]=reported_fault; }
    rx_header=(FDCAN_RxHeaderTypeDef){.Identifier=moteus_make_can_id(0,(wrong_id?1-i:i)==0 ? ARM_J0_ID : ARM_J1_ID,false),
        .DataLength=9,.FDFormat=FDCAN_FD_CAN,.BitRateSwitch=FDCAN_BRS_ON,.RxFrameType=FDCAN_DATA_FRAME};
    ready=true;HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
}
HAL_StatusTypeDef moteus_can_transmit(FDCAN_HandleTypeDef *can,const moteus_can_frame_t *f)
{
    unsigned i=idx(moteus_get_dest_id(f->id));
    assert(can==&hfdcan1 && f->is_fd && f->brs); ++sent[i];
    float regs[64];for(unsigned j=0;j<64;++j) regs[j]=NAN;
    unsigned mask=0;bool wrote=false;uint8_t mode=255;
    for(unsigned at=0;at<f->len;) {
        unsigned op=f->data[at++];if(op==MOTEUS_OP_NOP) continue;
        unsigned count=op&3;if(!count) count=f->data[at++];
        unsigned addr=f->data[at++];assert(addr+count<=64);
        if(op&0x10) {
            for(unsigned j=0;j<count;++j) mask|=1U<<(addr+j);
        } else if(addr==0) {
            assert(count==1 && op==1);wrote=true;mode=f->data[at++];
            for(unsigned j=0;j<64;++j) regs[j]=NAN;
        } else {
            assert((op&0x0c)==0x0c);
            for(unsigned j=0;j<count;++j) { memcpy(&regs[addr+j],f->data+at,4);at+=4; }
        }
    }
    assert(mask==0x8003U);
    if(!wrote) ++queries[i];
    else if(mode==MOTEUS_MODE_STOPPED) initial_stop_at[i]=clock_ms;
    else {
        ++moves[i];last_motion[i]=clock_ms;
        assert(mode==MOTEUS_MODE_POSITION && queries[0] && queries[1] && initial_stop_at[0] && initial_stop_at[1]);
        assert(regs[0x22]==1.0f && regs[0x25]==3.0f && regs[0x27]==0.2f);
        assert(regs[0x28]==0.1f && regs[0x29]==0.1f);
        if(isnan(regs[0x20])) {
            assert(arm.phase==(i==0?SEEK_J0:SEEK_J1) && !contact[i]);
            assert(z_physical==0 && regs[0x21]==-0.1f);
            ++seek_count[i];
        } else {
            assert(isfinite(regs[0x20]) && fabsf(regs[0x21])<=0.100001f);
            if(!freeze_feedback) physical[i]=regs[0x20];
        }
    }
    if(tx_bad) return HAL_ERROR;
    if(missing!=(int)i) wire_reply(i);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *can, FDCAN_FilterTypeDef *filter)
{
    assert(can==&hfdcan1 && filter->FilterID1==GAME_COMMAND && filter->FilterID2==GAME_EVENT_ACK &&
           filter->FilterConfig==FDCAN_FILTER_TO_RXFIFO1);
    return HAL_OK;
}
static void reset(int absent_driver)
{
    memset(&gpio_a,0,sizeof gpio_a);memset(&gpio_b,0,sizeof gpio_b);memset(&gpio_c,0,sizeof gpio_c);
    memset(&mock_tim1,0,sizeof mock_tim1);memset(&mock_tim3,0,sizeof mock_tim3);
    memset(tmc_regs,0,sizeof tmc_regs);memset(edges,0,sizeof edges);memset(timer_phase,0,sizeof timer_phase);
    memset(sent,0,sizeof sent);memset(queries,0,sizeof queries);memset(moves,0,sizeof moves);
    memset(last_motion,0,sizeof last_motion);memset(initial_stop_at,0,sizeof initial_stop_at);
    memset(seek_count,0,sizeof seek_count);
    memset(&arm,0,sizeof arm);
    clock_ms=irq_mask=init_count=magnet_on_count=magnet_off_count=0;
    pwm_busy[0]=pwm_busy[1]=false;
    z_glitch=false;
    reference[0]=1.25f; reference[1]=-0.375f;
    physical[0]=4.0f; physical[1]=-2.0f;
    z_physical=20000; contact[0]=contact[1]=false;
    qdd_stuck[0]=qdd_stuck[1]=false;
    force_pressed=z_stuck=ready=malformed=wrong_id=tx_bad=freeze_feedback=drive_fault=false;
    missing=-1; reported_mode=MOTEUS_MODE_POSITION; reported_fault=0;
    for (int i=0; i<2; ++i) if (i!=absent_driver) tmc_regs[i][TMC2240_IOIN] = 0x40000000;
    assert(arm_can_init());
}
static void advance_ms(unsigned duration)
{
    for(unsigned n=0;n<duration;++n) {
        ++clock_ms;
        for(unsigned i=0;i<2;++i) {
            bool seeking=arm.phase==(i==0?SEEK_J0:SEEK_J1);
            if(seeking && !qdd_stuck[i] && clock_ms-arm.phase_at>=500U) {
                contact[i]=true;physical[i]=reference[i]+(arm.returning?0.002f:0.0f);
            } else if(!seeking && arm.phase!=(i==0?SAMPLE_J0:SAMPLE_J1)) contact[i]=false;
        }
        TIM_TypeDef *timers[2]={&mock_tim1,&mock_tim3};
        for(unsigned i=0;i<2;++i) {
            TIM_TypeDef *t=timers[i];
            if(t->CR1&TIM_CR1_CEN) {
                timer_phase[i]+=1000U;
                while((t->CR1&TIM_CR1_CEN) && timer_phase[i]>=t->ARR+1U) {
                    timer_phase[i]-=t->ARR+1U;assert(driver_enabled(i));++edges[i];
                    if(i==0) z_physical+=dir_high(i)?-1:1;
                    t->CNT=0;t->SR|=TIM_FLAG_UPDATE;
                    if(i==0) TIM1_UP_TIM16_IRQHandler();else TIM3_IRQHandler();
                }
            }
        }
        arm_tick();
        arm_poll();
        if (arm.state==ARM_MOVING && arm.phase==TO_PLACE) {
            ArmTransfer *t = &arm.transfers[arm.index];
            int32_t z = (int32_t)lroundf(fmaxf(0,fminf(t->pick.depth,t->place.depth)-ARM_LIFT_MM)*ARM_Z_PULSES_PER_MM);
            assert(z_physical == z && (gpio_b.ODR&ELECTRO_MAGNET_TOGGLE_Pin));
        }
        if (arm.state==ARM_MOVING && arm.phase==RETURN_HOME) assert(z_physical==0);
    }
}
static ArmTransfer jobs[] = {
    {{0.06f,0.21f,117.5f},{0.11f,0.23f,95},25.2f},
    {{0.11f,0.23f,95},{0.08f,0.10f,108},-57.6f}
};
int main(void)
{
    for (unsigned count=1; count<=2; ++count) {
        reset(-1);
        assert(arm_init()==ARM_IDLE);
        arm_probe();
        advance_ms(500);
        assert(arm.state==ARM_IDLE && !moves[0] && !moves[1] && !edges[0] && !edges[1]);
        for (unsigned batch=0; batch<2; ++batch) {
            assert(arm_start(jobs,count));
            assert(!arm_start(jobs,count));
            advance_ms(100000);
            assert(arm.state==ARM_COMPLETE);
            assert(magnet_on_count==(batch+1)*count && magnet_off_count==magnet_on_count);
            assert(axes_tool_steps()==0 && axes_z_steps()==0 && z_physical==0);
        }
    }
    reset(-1); assert(arm_init()==ARM_IDLE);
    ArmTransfer invalid = jobs[0]; invalid.place.depth=NAN;
    assert(!arm_start(&invalid,1) && !arm_start(jobs,3));
    missing=0; arm_probe(); advance_ms(500); assert(arm.state==ARM_QDD_FAULT && !edges[0]);
    reset(0); assert(arm_init()==ARM_Z_FAULT);
    reset(1); assert(arm_init()==ARM_TOOL_FAULT);
    reset(-1); assert(arm_init()==ARM_IDLE);
    z_stuck=true; assert(arm_start(jobs,1)); advance_ms(15000); assert(arm.state==ARM_Z_FAULT);
    reset(-1); assert(arm_init()==ARM_IDLE); assert(arm_start(jobs,1));
    for (unsigned i=0; i<40000 && arm.phase!=TO_PLACE; ++i) advance_ms(1);
    assert(arm.phase==TO_PLACE); missing=1; advance_ms(300);
    assert(arm.state==ARM_QDD_FAULT && (gpio_b.ODR&ELECTRO_MAGNET_TOGGLE_Pin));
    for (unsigned kind=0; kind<3; ++kind) {
        reset(-1); assert(arm_init()==ARM_IDLE && arm_start(jobs,2));
        for (unsigned n=0; n<40000 && arm.phase!=TO_PLACE; ++n) advance_ms(1);
        assert(arm.phase==TO_PLACE);
        if (kind==0) reported_mode=MOTEUS_MODE_FAULT;
        else if (kind==1) reported_mode=MOTEUS_MODE_TIMEOUT;
        else reported_fault=7;
        advance_ms(100);
        assert(arm.state==ARM_DRIVE_FAULT && !axes_z_busy() && !axes_tool_busy());
        assert(magnet_on_count==1 && magnet_off_count==0 && (gpio_b.ODR&ELECTRO_MAGNET_TOGGLE_Pin));
        assert(!arm_start(jobs,1));
        unsigned stopped=edges[0]+edges[1]; advance_ms(5000); assert(stopped==edges[0]+edges[1]);
    }
    puts("PASS live motion code, CAN serialization, pickup/place geometry, step interrupts, return home, device faults");
}
