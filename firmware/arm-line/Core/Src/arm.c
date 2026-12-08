#include "arm.h"
#include "tim.h"

/* 【失联停转时间】超过此毫秒数未收到舵机指令就停转。
 * 按住期间指令会续期。夹爪行程限位和单次按住时长限制尚未实现。 */
#define ARM_TIMEOUT_MS 250U
/* 【改正反转脉宽】五路共用偏移量。正转加偏移，反转减偏移（单位 µs）。 */
#define ARM_DRIVE_OFFSET_US 150
#define ARM_SERVO_COUNT 5U

static TIM_HandleTypeDef * const servoTimer[] = {&htim10, &htim11, &htim12, &htim12, &htim13};
static const uint32_t servoChannel[] = {TIM_CHANNEL_1, TIM_CHANNEL_1, TIM_CHANNEL_1,
                                      TIM_CHANNEL_2, TIM_CHANNEL_1};

/* 【改停转脉宽】可在 Keil Watch 调 C1_ArmNeutralUs[3] 校准夹爪。
 * 顺序为底座、手腕、升降、夹爪、末端旋转，单位 µs。 */
volatile uint16_t C1_ArmNeutralUs[ARM_SERVO_COUNT] = {1500, 1500, 1500, 1500, 1500};
static uint8_t started[ARM_SERVO_COUNT];
static uint8_t moving;
static uint32_t lastArmMs;

static void WriteServo(uint8_t servo, int8_t direction)
{
  /* 未操作的通道不上电输出。操作过的通道用中位脉宽停转。 */
  if (!started[servo] && direction == 0) return;
  int32_t neutral = C1_ArmNeutralUs[servo];
  /* 【停转脉宽限幅】限制中位校准值范围为 1300～1700 µs。 */
  if (neutral < 1300) neutral = 1300;
  if (neutral > 1700) neutral = 1700;
  const uint32_t pulse = (uint32_t)(neutral + direction * ARM_DRIVE_OFFSET_US);
  TIM_HandleTypeDef *timer = servoTimer[servo];
  const uint32_t channel = servoChannel[servo];
  __HAL_TIM_SET_COMPARE(timer, channel, (pulse + 1U) / 2U); /* 每计数 2 µs。 */
  if (!started[servo]) {
    if (HAL_TIM_PWM_Start(timer, channel) != HAL_OK) Error_Handler();
    started[servo] = 1U;
  }
}

void Arm_Stop(void)
{
  moving = 0U;
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; ++i) WriteServo(i, 0);
}

void Arm_Command(const char *directions, uint32_t receivedMs)
{
  /* 整帧验证通过后才更新，避免错帧只更新了一部分舵机。 */
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; ++i) {
    if (directions[i] != '+' && directions[i] != '-' && directions[i] != '0') {
      Arm_Stop();
      return;
    }
  }
  moving = 0U;
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; ++i) {
    /* 【松手停转】App 松开按钮时发送 0，对应舵机输出停转脉宽。 */
    const int8_t direction = (directions[i] == '+') - (directions[i] == '-');
    WriteServo(i, direction);
    if (direction) moving = 1U;
  }
  lastArmMs = receivedMs;
}

void Arm_Tick(uint32_t now)
{
  if (moving && (uint32_t)(now - lastArmMs) >= ARM_TIMEOUT_MS) Arm_Stop();
}

void ArmEmergencyOff(void)
{
  TIM10->CCER = 0;
  TIM11->CCER = 0;
  TIM12->CCER = 0;
  TIM13->CCER = 0;
}
