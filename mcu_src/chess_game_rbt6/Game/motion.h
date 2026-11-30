#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct { float j0, j1, depth; } ArmPose;
typedef struct { ArmPose pick, place; float rotation; } ArmTransfer;
typedef enum { ARM_IDLE, ARM_MOVING, ARM_COMPLETE, ARM_QDD_FAULT, ARM_Z_FAULT, ARM_TOOL_FAULT, ARM_DRIVE_FAULT, ARM_INTERRUPTED } ArmState;

/* CAN and motor drivers are initialized independently so a driver fault can be reported. */
bool arm_can_init(void);
ArmState arm_init(void);
void arm_probe(void);
void arm_abort(void);
bool arm_start(const ArmTransfer *transfers, unsigned count);
ArmState arm_poll(void);
void arm_tick(void);
