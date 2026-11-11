#include "scara_hal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../../Core/Src/scara.c"

GPIO_TypeDef gpio_a, gpio_c;
FDCAN_HandleTypeDef hfdcan1;
SPI_HandleTypeDef hspi3;
TIM_HandleTypeDef htim1;
static QDDJoint_t joints[2];
static EndEffector_t ef;
static uint32_t tick;
static unsigned stops, updates, ef_updates, homes[2], commands[2], ef_commands;
static bool reject_second, invalid_home, ef_fail_when_checked;
uint32_t HAL_GetTick(void) { return tick; }
QDDJoint_t *qdd_joint_init(FDCAN_HandleTypeDef *can, uint32_t id,
                          const QddHomeConfig *config, uint8_t ratio)
{
    assert(can == &hfdcan1 && config != NULL && ratio != 0);
    assert(id == 1 || id == 2);
    joints[id - 1].id = id;
    return &joints[id - 1];
}
void qdd_joint_destroy(QDDJoint_t *j) { (void)j; }
bool qdd_joint_failed(const QDDJoint_t *j) { return !j || j->state == QDD_FAILED; }
bool qdd_home_config_valid(const QDDJoint_t *j) { return j != NULL && !invalid_home; }
void qdd_joint_stop_all(void) { ++stops; }
bool qdd_calibrate(QDDJoint_t *j)
{
    ++homes[j->id - 1];
    j->calibrated = false; j->is_busy = true; j->state = QDD_HOME_STOP; j->settled = 0;
    return true;
}
void qdd_joint_update_all(void)
{
    if (ef.error != EF_OK) assert(assembly.halted);
    ++updates;
}
HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t *j, float position)
{
    assert(isfinite(position));
    ++commands[j->id - 1];
    if (reject_second && j->id == 2) return HAL_ERROR;
    j->is_busy = true; j->settled = 0;
    return HAL_OK;
}
EndEffector_t *end_effector_init(SPI_HandleTypeDef *spi, TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(spi == &hspi3 && timer == &htim1 && channel == TIM_CHANNEL_1);
    return &ef;
}
EndEffectorError_t end_effector_error(const EndEffector_t *e) { return e->error; }
void end_effector_halt(EndEffector_t *e) { e->busy = false; e->error = EF_HALTED; }
void end_effector_run(EndEffector_t *e) { assert(e == &ef); ++ef_updates; }
bool end_effector_check_busy(EndEffector_t *e)
{
    if (ef_fail_when_checked) { e->error = EF_CONFIG_ERROR; e->busy = false; }
    return e->busy;
}
float end_effector_height(const EndEffector_t *e) { return e->height; }
bool end_effector_move_to_height(EndEffector_t *e, float depth)
{
    ++ef_commands; e->height = depth; e->busy = true; return true;
}
bool end_effector_pickup(EndEffector_t *e, float depth, float carry, float rotation)
{
    assert(depth > carry && isfinite(rotation));
    ++ef_commands; e->busy = true; e->magnet = true; return true;
}
bool end_effector_place(EndEffector_t *e, float depth, float carry)
{
    assert(depth > carry); ++ef_commands; e->busy = true; return true;
}
static Scara_t *reset(void)
{
    memset(&assembly, 0, sizeof assembly); initialized = false;
    memset(joints, 0, sizeof joints); memset(&ef, 0, sizeof ef);
    tick = stops = updates = ef_updates = ef_commands = 0;
    memset(homes, 0, sizeof homes); memset(commands, 0, sizeof commands);
    reject_second = invalid_home = ef_fail_when_checked = false;
    return scara_init();
}
static void settled(unsigned i)
{
    joints[i].state = QDD_HOLD; joints[i].calibrated = true;
    joints[i].is_busy = false; joints[i].settled = QDD_SETTLED_REPLIES;
}
static Scara_t *home(void)
{
    Scara_t *s = reset(); assert(s != NULL && !scara_homed(s));
    assert(scara_home_start(s));
    if (QDD_HOME_ORDER == 2) assert(homes[0] == 1 && homes[1] == 1);
    else {
        unsigned first = QDD_HOME_ORDER == 1 ? 1 : 0;
        assert(homes[first] == 1 && homes[1-first] == 0);
        joints[first].calibrated = true;
        scara_run(s);
        assert(homes[1-first] == 0); /* homed alone is not settled */
        settled(first); scara_run(s);
        assert(homes[1-first] == 1 && !scara_homed(s));
    }
    settled(0); settled(1); scara_run(s);
    assert(scara_homed(s) && scara_joints_settled(s));
    return s;
}
int main(void)
{
    Scara_t *s = reset(); invalid_home = true;
    assert(!scara_home_start(s) && homes[0] == 0 && homes[1] == 0);
    s = home();
    assert(scara_targets_valid(-0.15f, -0.15f));
    assert(!scara_targets_valid(NAN, 0) && !scara_targets_valid(0, INFINITY));
    assert(!scara_targets_valid(1, 0) && !scara_targets_valid(-2, 0));
    assert(!scara_move_joints(s, -0.1f, 1));
    assert(commands[0] == 0 && commands[1] == 0); /* validate pair before submission */
    ef.height = 30;
    assert(!scara_move_joints(s, -0.1f, -0.1f));
    ef.height = FSM_CARRY_DEPTH_MM; ef.busy = true;
    assert(!scara_move_joints(s, -0.1f, -0.1f));
    unsigned before = updates;
    scara_run(s); assert(updates == before + 1 && ef_updates == updates);
    ef.busy = false;
    assert(scara_move_joints(s, -0.1f, -0.1f));
    assert(!scara_pickup(s, 70, 0, 30)); /* neither joint settled yet */
    settled(0); settled(1);
    assert(scara_pickup(s, 70, 0, 30));
    before = updates; for (unsigned i = 0; i < 5; ++i) scara_run(s);
    assert(updates == before + 5 && ef_updates == updates);
    assert(ef.magnet);
    scara_halt(s); assert(scara_failed(s) && !scara_homed(s) && ef.magnet);
    assert(!scara_home_start(s) && !scara_move_joints(s, 0, 0));
    unsigned stopped = stops;
    for (unsigned i = 0; i < 20; ++i) { tick += QDD_REFRESH_MS; scara_run(s); }
    assert(stops == stopped + 10 && ef.magnet);
    s = home(); reject_second = true;
    assert(!scara_move_joints(s, -0.1f, -0.1f));
    assert(commands[0] == 1 && commands[1] == 1 && scara_failed(s));
    s = reset(); ef_fail_when_checked = true;
    assert(!scara_home_start(s) && homes[0] == 0 && homes[1] == 0 && s->halted);
    s = home(); ef_fail_when_checked = true;
    assert(!scara_move_joints(s, -0.1f, -0.1f));
    assert(commands[0] == 0 && commands[1] == 0 && s->halted);
    s = home(); ef.error = EF_CONFIG_ERROR; ef.magnet = true;
    stopped = stops; before = updates;
    scara_run(s);
    assert(s->halted && ef.magnet && stops > stopped && updates == before + 1);
    s = home(); ef.magnet = true; joints[1].state = QDD_FAILED;
    scara_run(s); assert(s->halted && ef.magnet);
    printf("PASS scara adapter order %u: homing, pair validation, carry clearance, service, halt and STOP retries\n", QDD_HOME_ORDER);
    return 0;
}
