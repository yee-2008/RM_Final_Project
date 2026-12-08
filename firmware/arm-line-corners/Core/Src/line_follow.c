#include "main.h"
#include "line_follow.h"
#include <math.h>

/* 后排传感器物理左右反装，读数掩码仍按 OUT1 到 OUT8 保存。 */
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

/* Keil Watch 可调四项基础速度与比例。 */
volatile uint8_t C1_LineFrontMask;
volatile uint8_t C1_LineRearMask;
volatile float C1_LineForwardMmS = 25.0f;
volatile float C1_LineTurnMmS = 14.0f;
volatile float C1_LineLateralGain = 6.0f;
volatile float C1_LineYawGain = 12.0f;

typedef enum {
  LINE_STARTUP,       /* 起跑横线期间只向前，直到中心纵线可辨 */
  LINE_TRACKING,      /* 常规比例循迹 */
  LINE_RECOVERING,    /* 前排失线后向最近一次弯道方向找线 */
  LINE_STOPPED
} LineState;

static LineState line_state;
static uint32_t reset_ms;
static uint32_t lost_ms;
static uint32_t last_turn_ms;
static int8_t last_turn_direction;
static uint8_t center_samples;

/* 机械最大范围为阵列两端，抵消异常读数避免输出越界。 */
static float Clamp(float value, float limit)
{
  if (!isfinite(value)) return 0.0f;
  if (value > limit) return limit;
  if (value < -limit) return -limit;
  return value;
}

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

static uint8_t IsFragmentedBranch(uint8_t mask)
{
  uint8_t runs = 0U;
  uint8_t previous = 0U;
  for (uint8_t i = 0U; i < 8U; ++i) {
    uint8_t current = (uint8_t)((mask >> i) & 1U);
    if (current && !previous) ++runs;
    previous = current;
  }
  return runs >= 2U && (mask & 0x07U) != 0U && (mask & 0xE0U) != 0U;
}

void Line_Reset(void)
{
  line_state = LINE_STARTUP;
  reset_ms = HAL_GetTick();
  lost_ms = 0U;
  last_turn_ms = 0U;
  last_turn_direction = 0;
  center_samples = 0U;
  C1_LineFrontMask = 0U;
  C1_LineRearMask = 0U;
}

uint8_t Line_Update(float *forward, float *left, float *turn)
{
  const uint32_t now = HAL_GetTick();
  const LineReading front = ReadRow(front_inputs, 0U);
  const LineReading rear = ReadRow(rear_inputs, 1U);
  const uint8_t center_seen = (front.mask & 0x18U) != 0U;
  const float line_position = front.offset;
  const float heading_error = front.offset - rear.offset;

  C1_LineFrontMask = front.mask;
  C1_LineRearMask = rear.mask;
  *forward = 0.0f;
  *left = 0.0f;
  *turn = 0.0f;

  if (line_state == LINE_STOPPED) return 0U;

  if (line_state == LINE_STARTUP) {
    /* 起点横线不参与选弯；中心窄线连续出现后才接管方向。 */
    *forward = front.count ? C1_LineForwardMmS : 0.0f;
    if (front.count <= 3U && center_seen) {
      if (++center_samples >= 3U) {
        line_state = LINE_TRACKING;
        center_samples = 0U;
      }
    } else {
      center_samples = 0U;
    }
    if (front.count == 0U && (uint32_t)(now - reset_ms) > 100U) {
      line_state = LINE_STOPPED;
      *forward = 0.0f;
      return 0U;
    }
    if ((uint32_t)(now - reset_ms) > 1800U) {
      *forward = 0.0f;
      line_state = LINE_STOPPED;
      return 0U;
    }
    return 1U;
  }

  if ((line_state == LINE_TRACKING || line_state == LINE_RECOVERING) &&
      IsFragmentedBranch(front.mask) && IsFragmentedBranch(rear.mask)) {
    /* 前后排都看到分开的多段线，存在岔路歧义，停车等待人工选择。 */
    line_state = LINE_STOPPED;
    return 0U;
  }

  if ((line_state == LINE_TRACKING || line_state == LINE_RECOVERING) &&
      IsWideBar(front)) {
    /* 整排横线或宽路口无法判断前进方向，先停下等待人工选择。 */
    line_state = LINE_STOPPED;
    return 0U;
  }

  if (line_state == LINE_TRACKING && front.count == 0U) {
    line_state = LINE_RECOVERING;
    lost_ms = now;
    if ((uint32_t)(now - last_turn_ms) > 500U) last_turn_direction = 0;
    /* 后排已换算成车体左右坐标，只根据明显偏离中心的读数估计方向。 */
    if (last_turn_direction == 0 && rear.count != 0U) {
      if (rear.offset > 0.5f) last_turn_direction = 1;
      if (rear.offset < -0.5f) last_turn_direction = -1;
    }
    if (last_turn_direction == 0) {
      line_state = LINE_STOPPED;
      return 0U;
    }
  }

  if (line_state == LINE_RECOVERING) {
    /* 1400 ms 大于 07 换向等待，给电机留出停稳和重新起转时间。 */
    if ((uint32_t)(now - lost_ms) > 1400U) {
      line_state = LINE_STOPPED;
      return 0U;
    }
    if (front.count != 0U && center_seen &&
        fabsf(front.offset) <= 0.75f && fabsf(heading_error) <= 1.25f) {
      if (++center_samples >= 3U) {
        line_state = LINE_TRACKING;
        center_samples = 0U;
        *forward = fminf(C1_LineForwardMmS, 6.0f);
        return 1U;
      }
    } else {
      center_samples = 0U;
    }
    *turn = (float)last_turn_direction * C1_LineTurnMmS;
    return 1U;
  }

  if (line_position > 0.5f) {
    last_turn_direction = 1;
    last_turn_ms = now;
  } else if (line_position < -0.5f) {
    last_turn_direction = -1;
    last_turn_ms = now;
  } else if ((uint32_t)(now - last_turn_ms) > 500U) {
    last_turn_direction = 0;
  }

  const float corner_threshold = 2.0f;
  const float turn_correction = Clamp(C1_LineYawGain * heading_error,
                                      C1_LineTurnMmS);

  if (fabsf(line_position) >= corner_threshold) {
    /* 黑线跑到阵列边缘时减速并用前排方向作强制转向，覆盖锐角与直角。 */
    *forward = fminf(C1_LineForwardMmS, 6.0f);
    *turn = line_position > 0.0f ? C1_LineTurnMmS : -C1_LineTurnMmS;
  } else {
    /* 偏线时横向追线，前后偏差不同则转向修正车头。 */
    *forward = C1_LineForwardMmS *
               (1.0f - 0.65f * fabsf(line_position) / corner_threshold);
    *left = Clamp(-C1_LineLateralGain * line_position,
                  C1_LineForwardMmS);
    *turn = turn_correction;
  }

  return 1U;
}
