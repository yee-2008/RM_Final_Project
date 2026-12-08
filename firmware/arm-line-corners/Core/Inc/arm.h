#ifndef ARM_H
#define ARM_H

#include <stdint.h>

/* 舵机序号与中文 App 一致：底座、手腕、升降、夹爪、末端旋转。 */
void Arm_SetAngle(uint8_t servo, uint8_t angle);
void ArmEmergencyOff(void);

#endif
