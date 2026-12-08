#ifndef ARM_H
#define ARM_H

#include <stdint.h>

/* R 帧中五个字符依次为底座、手腕、升降、夹爪、末端旋转。 */
void Arm_Command(const char *directions, uint32_t receivedMs);
void Arm_Stop(void);
void Arm_Tick(uint32_t now);
void ArmEmergencyOff(void);

#endif
