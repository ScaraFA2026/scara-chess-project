/* Reuse the peripheral simulator, but exercise a deliberately different set of
 * mechanics settings. Expected wire register/pulse results are supplied by each
 * scenario rather than obtained from the production conversion helpers. */
#define main default_end_effector_checks
#include "check_end_effector.c"
#undef main

int main(void)
{
    reset();
    for (unsigned id = 0; id < 2; ++id) {
        unsigned mres = (registers[id][TMC2240_CHOPCONF] & TMC2240_MRES_MASK) >> TMC2240_MRES_SHIFT;
        assert(mres == EXPECT_MRES);
    }
    assert(end_effector_move_to_height(ef, 1));
    finish(0, EXPECT_LIFT_PULSES);
    assert(end_effector_height(ef) == 1);
    assert(end_effector_move_to_height(ef, 0));
    finish(0, EXPECT_LIFT_PULSES);
    assert(end_effector_height(ef) == 0);
    assert(end_effector_rotate(ef, 90));
    finish(1, EXPECT_ROTATION_PULSES);
    assert(fabsf(end_effector_rotation(ef) - 90) < 1e-4f);
    destroy();
    printf("PASS end-effector config: %u microsteps, 2:1 rotation, TMC MRES %u and exact pulses\n", EF_MICROSTEPS, EXPECT_MRES);
    return 0;
}
