#include "arm.h"
#include "tim.h"

static TIM_HandleTypeDef * const servoTimer[] = {&htim10, &htim11, &htim12, &htim12, &htim13};
static const uint32_t servoChannel[] = {TIM_CHANNEL_1, TIM_CHANNEL_1, TIM_CHANNEL_1,
                                      TIM_CHANNEL_2, TIM_CHANNEL_1};
static uint8_t started[5];

/* 原机械臂代码的 250～1250 计数对应 0～180°。2 us/计数，
   50 Hz，脉宽 500～2500 us。使用 16 位保存比较值，避免原代码 8 位截断。 */
void Arm_SetAngle(uint8_t servo, uint8_t angle)
{
  if (servo >= 5U || angle > 180U) return;

  const uint16_t compare = (uint16_t)(250U + (1000U * angle + 90U) / 180U);
  TIM_HandleTypeDef *timer = servoTimer[servo];
  const uint32_t channel = servoChannel[servo];

  __HAL_TIM_SET_COMPARE(timer, channel, compare);
  if (!started[servo]) {
    /* 通道初始为禁用。第一条有效角度才启用这一轴，其它轴保持原状。 */
    if (HAL_TIM_PWM_Start(timer, channel) != HAL_OK) Error_Handler();
    started[servo] = 1U;
  }
}

void ArmEmergencyOff(void)
{
  TIM10->CCER = 0;
  TIM11->CCER = 0;
  TIM12->CCER = 0;
  TIM13->CCER = 0;
}
