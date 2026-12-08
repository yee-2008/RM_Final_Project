#include "main.h"
#include "line_follow.h"
#include <math.h>

/* 每排按插座 OUT1 到 OUT8 排列。后排模块反向安装，权重会单独反向。 */
typedef struct {
  GPIO_TypeDef *port;
  uint16_t pin;
} LineInput;

typedef struct {
  uint8_t mask;
  uint8_t count;
  float offset;
} LineReading;

static const LineInput front_inputs[8] = {
  {LINE_F0_GPIO_Port, LINE_F0_Pin}, {LINE_F1_GPIO_Port, LINE_F1_Pin},
  {LINE_F2_GPIO_Port, LINE_F2_Pin}, {LINE_F3_GPIO_Port, LINE_F3_Pin},
  {LINE_F4_GPIO_Port, LINE_F4_Pin}, {LINE_F5_GPIO_Port, LINE_F5_Pin},
  {LINE_F6_GPIO_Port, LINE_F6_Pin}, {LINE_F7_GPIO_Port, LINE_F7_Pin}
};
static const LineInput rear_inputs[8] = {
  {LINE_R0_GPIO_Port, LINE_R0_Pin}, {LINE_R1_GPIO_Port, LINE_R1_Pin},
  {LINE_R2_GPIO_Port, LINE_R2_Pin}, {LINE_R3_GPIO_Port, LINE_R3_Pin},
  {LINE_R4_GPIO_Port, LINE_R4_Pin}, {LINE_R5_GPIO_Port, LINE_R5_Pin},
  {LINE_R6_GPIO_Port, LINE_R6_Pin}, {LINE_R7_GPIO_Port, LINE_R7_Pin}
};

/* Keil Watch 可调前进速度、急转速度和两项纠偏比例。 */
volatile uint8_t C1_LineFrontMask;
volatile uint8_t C1_LineRearMask;
volatile float C1_LineForwardMmS = 25.0f;
volatile float C1_LineTurnMmS = 10.0f;
volatile float C1_LineLateralGain = 6.0f;
volatile float C1_LineYawGain = 12.0f;

typedef enum {
  LINE_STARTUP,       /* 越过起点横线并等待中间直线出现 */
  LINE_TRACKING,      /* 常规循迹 */
  LINE_CROSSING,      /* 前排确认横线，直行等待后排确认 */
  LINE_STOPPED
} LineState;

static LineState line_state;
static uint32_t reset_ms;
static uint8_t center_samples;
static uint32_t crossing_ms;

static LineReading ReadRow(const LineInput inputs[8], uint8_t reverse)
{
  LineReading reading = {0};
  for (uint8_t i = 0; i < 8; ++i) {
    if (HAL_GPIO_ReadPin(inputs[i].port, inputs[i].pin) == GPIO_PIN_SET) {
      reading.mask |= (uint8_t)(1U << i);
      reading.offset += reverse ? 3.5f - i : (float)i - 3.5f;
      ++reading.count;
    }
  }
  if (reading.count != 0U) reading.offset /= reading.count;
  return reading;
}

static uint8_t IsWideBar(LineReading row)
{
  return row.count >= 6U && (row.mask & 0x81U) == 0x81U;
}

void Line_Reset(void)
{
  line_state = LINE_STARTUP;
  reset_ms = HAL_GetTick();
  center_samples = 0;
  crossing_ms = 0U;
  C1_LineFrontMask = 0;
  C1_LineRearMask = 0;
}

uint8_t Line_Update(float *forward, float *left, float *turn)
{
  const uint32_t now = HAL_GetTick();
  const LineReading front = ReadRow(front_inputs, 0U);
  const LineReading rear = ReadRow(rear_inputs, 1U);
  const uint8_t center_seen = (front.mask & 0x18U) != 0U;

  C1_LineFrontMask = front.mask;
  C1_LineRearMask = rear.mask;
  *forward = 0.0f;
  *left = 0.0f;
  *turn = 0.0f;

  if (line_state == LINE_STOPPED) return 0U;

  if (line_state == LINE_STARTUP) {
    /* 起点横线往往同时触发整排传感器，等中心线收窄后再开始判断弯道。 */
    if (front.count == 0U && (uint32_t)(now - reset_ms) > 100U) {
      line_state = LINE_STOPPED;
      return 0U;
    }
    *forward = front.count ? C1_LineForwardMmS : 0.0f;
    if (front.count <= 3U && center_seen) {
      if (++center_samples >= 3U) {
        line_state = LINE_TRACKING;
        center_samples = 0U;
      }
    } else {
      center_samples = 0U;
    }
    if ((uint32_t)(now - reset_ms) > 1800U) {
      *forward = 0.0f;
      line_state = LINE_STOPPED;
      return 0U;
    }
    return 1U;
  }

  if (line_state == LINE_TRACKING && IsWideBar(front)) {
    line_state = LINE_CROSSING;
    crossing_ms = now;
  }
  if (line_state == LINE_CROSSING) {
    /* 让车体完整越过横线，再停车，避免前排刚压线就停在交叉处。 */
    if (IsWideBar(rear) || (uint32_t)(now - crossing_ms) > 1800U) {
      line_state = LINE_STOPPED;
      return 0U;
    }
    *forward = C1_LineForwardMmS;
    return 1U;
  }

  if (front.count == 0U) {
    /* 基础版在前排失线时停车，避免盲目搜索造成偏离路线。 */
    line_state = LINE_STOPPED;
    return 0U;
  }

  *forward = C1_LineForwardMmS;
  *left = -C1_LineLateralGain * front.offset;
  /* 两排相加可区分车身整体偏移与车头偏航。 */
  if (rear.count != 0U) {
    *turn = C1_LineYawGain * (front.offset - rear.offset);
  }
  if (front.count >= 3U && fabsf(front.offset) >= 1.0f) {
    /* 传感器阵列看到线明显移向一侧时，低速原地对准。 */
    *forward = 0.0f;
    *left = 0.0f;
    *turn = front.offset > 0.0f ? C1_LineTurnMmS : -C1_LineTurnMmS;
  }
  return 1U;
}
