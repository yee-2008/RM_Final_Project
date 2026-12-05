#ifndef DRIVE_H
#define DRIVE_H

#include "actuators.h"

#define DRIVE_WHEEL_COUNT 4U

/* Wheel order: FL, FR, RL, RR. Full command is in rad/s, limit in permille. */
HAL_StatusTypeDef Motor_Init(const MotorDriver config[DRIVE_WHEEL_COUNT],
                            float full_command, uint16_t limit, uint32_t reversal_delay);
void Motor_Stop(void);
void Motor_ApplyWheelTargets(void);

#endif
