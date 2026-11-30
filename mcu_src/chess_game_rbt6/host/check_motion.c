/* Real motion code and simulated hardware. */
#include "simulated_arm.h"

static void reset(int absent_driver)
{
    reset_hardware(absent_driver);
    assert(arm_can_init());
}
static void advance_ms(unsigned duration)
{
    for (unsigned n=0; n<duration; ++n) {
        advance_hardware_ms();
        arm_tick();
        arm_poll();
        check_in_flight_pose();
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
