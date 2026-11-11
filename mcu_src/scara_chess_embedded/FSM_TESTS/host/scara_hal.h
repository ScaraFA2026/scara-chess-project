#ifndef SCARA_TEST_HAL_H
#define SCARA_TEST_HAL_H
#include <stdbool.h>
#include <stdint.h>
#define INC_QDD_JOINT_H_
#define INC_END_EFFECTOR_H_
typedef struct { unsigned id; } GPIO_TypeDef;
typedef struct { unsigned id; } FDCAN_HandleTypeDef;
typedef struct { unsigned id; } SPI_HandleTypeDef;
typedef struct { unsigned id; } TIM_HandleTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
extern GPIO_TypeDef gpio_a, gpio_c;
#define GPIOA (&gpio_a)
#define GPIOC (&gpio_c)
#define GPIO_PIN_4 16U
#define GPIO_PIN_3 8U
#define GPIO_PULLUP 1U
#define TIM_CHANNEL_1 0U
#include "qdd_homing_config.h"
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState active_level;
    uint32_t pull;
    int direction;
    float speed_rev_s, accel_rev_s2, torque_nm;
    float max_travel_rev, backoff_rev;
    uint32_t timeout_ms, debounce_ms;
} QddHomeConfig;
typedef enum { QDD_IDLE, QDD_HOME_STOP, QDD_HOLD, QDD_FAILED } QddState;
typedef struct {
    QddState state;
    bool calibrated, is_busy;
    uint8_t settled;
    uint32_t id;
} QDDJoint_t;
typedef enum { EF_OK, EF_CONFIG_ERROR, EF_HALTED } EndEffectorError_t;
typedef struct { bool busy, magnet; float height; EndEffectorError_t error; } EndEffector_t;
uint32_t HAL_GetTick(void);
QDDJoint_t *qdd_joint_init(FDCAN_HandleTypeDef *, uint32_t, const QddHomeConfig *, uint8_t);
void qdd_joint_destroy(QDDJoint_t *);
bool qdd_joint_failed(const QDDJoint_t *);
bool qdd_home_config_valid(const QDDJoint_t *);
void qdd_joint_stop_all(void);
bool qdd_calibrate(QDDJoint_t *);
void qdd_joint_update_all(void);
HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t *, float);
EndEffector_t *end_effector_init(SPI_HandleTypeDef *, TIM_HandleTypeDef *, uint32_t);
EndEffectorError_t end_effector_error(const EndEffector_t *);
void end_effector_halt(EndEffector_t *);
void end_effector_run(EndEffector_t *);
bool end_effector_check_busy(EndEffector_t *);
float end_effector_height(const EndEffector_t *);
bool end_effector_move_to_height(EndEffector_t *, float);
bool end_effector_pickup(EndEffector_t *, float, float, float);
bool end_effector_place(EndEffector_t *, float, float);
#endif
