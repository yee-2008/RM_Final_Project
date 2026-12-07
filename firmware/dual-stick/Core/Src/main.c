/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  TIM_HandleTypeDef *timer;
  uint32_t channel;
  GPIO_TypeDef *in1Port;
  uint16_t in1Pin;
  GPIO_TypeDef *in2Port;
  uint16_t in2Pin;
} Motor;

typedef struct {
  float kp;
  float ki;
  float kd;
} WheelPidGains;

typedef enum {
  PID_STRAIGHT,
  PID_STRAFE,
  PID_DIAGONAL,
  PID_TURN
} WheelPidMode;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 【调试参数】PWM 上限使用千分比，其余三项时间使用毫秒。 */
#define PWM_LIMIT 1000 /* 千分比，1000 = 100%。 */
#define REMOTE_TIMEOUT_MS 250U /* 失联阈值。 */
#define REVERSAL_DELAY_MS 500U /* 换向滑停等待。 */
#define CONTROL_PERIOD_MS 10U /* 更新电机输出的间隔。 */
/* 【松手刹车】沿用本工程的 100% / 200 ms 设置，实车确认制动峰值电流。 */
#define BRAKE_DUTY_PERMILLE 1000U
#define BRAKE_DURATION_MS 200U
/* 【转向调参】右杆满量程时的单轮目标。100 mm/s 对应 100% 前馈。 */
#define TURN_WHEEL_MAX_MM_S 100.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 轮序固定为左前、右前、左后、右后。每项绑定 PWM 通道和两根方向线。 */
static const Motor motors[4] = {
  {&htim5, TIM_CHANNEL_1, FL_IN1_GPIO_Port, FL_IN1_Pin, FL_IN2_GPIO_Port, FL_IN2_Pin},
  {&htim9, TIM_CHANNEL_1, FR_IN1_GPIO_Port, FR_IN1_Pin, FR_IN2_GPIO_Port, FR_IN2_Pin},
  {&htim5, TIM_CHANNEL_3, RL_IN1_GPIO_Port, RL_IN1_Pin, RL_IN2_GPIO_Port, RL_IN2_Pin},
  {&htim5, TIM_CHANNEL_4, RR_IN1_GPIO_Port, RR_IN1_Pin, RR_IN2_GPIO_Port, RR_IN2_Pin}
};

static int8_t outputDirection[4];
static int8_t lastDirection[4];
static uint32_t offSince[4];
static float wheelTarget[4];
static WheelPidMode pidMode;
static uint32_t lastCommandMs;
static uint8_t commandActive;
static char frame[32];
static uint32_t frameLength;
static uint32_t firstByteMs;
static uint8_t discardLine;
static uint32_t lastControlMs;
static uint32_t brakeStartedMs;
static uint8_t brakeActive;

/* 【直行 PID】Kp 分轮，Ki/Kd 共用。反馈单位 rad/s。 */
volatile float C1_WheelKp[4] = {60.0f, 60.0f, 60.0f, 60.0f};
volatile float C1_WheelKi = 0.0f;
volatile float C1_WheelKd = 0.0f;

/* 【分模式 PID】行顺序左前、右前、左后、右后；每行 {Kp, Ki, Kd}。 */
/* 【左右平移 PID】左摇杆纯向左或向右推。 */
volatile WheelPidGains C1_StrafePid[4] = {
  {60.0f, 0.0f, 0.0f}, /* 左前 */
  {60.0f, 0.0f, 0.0f}, /* 右前 */
  {60.0f, 0.0f, 0.0f}, /* 左后 */
  {60.0f, 0.0f, 0.0f}  /* 右后 */
};

/* 【45° 斜移 PID】左摇杆推向左前、右前、左后、右后。 */
volatile WheelPidGains C1_DiagonalPid[4] = {
  {60.0f, 0.0f, 0.0f}, /* 左前 */
  {60.0f, 0.0f, 0.0f}, /* 右前 */
  {60.0f, 0.0f, 0.0f}, /* 左后 */
  {60.0f, 0.0f, 0.0f}  /* 右后 */
};

/* 【原地左右转 PID】左摇杆回中，只推右摇杆。 */
volatile WheelPidGains C1_TurnPid[4] = {
  {60.0f, 0.0f, 0.0f}, /* 左前 */
  {60.0f, 0.0f, 0.0f}, /* 右前 */
  {60.0f, 0.0f, 0.0f}, /* 左后 */
  {60.0f, 0.0f, 0.0f}  /* 右后 */
};

volatile float C1_WheelSpeed[4];

/* 朝车头方向转一整圈的编码器带符号计数，台架实测后修改。 */
static const int32_t countsPerTurn[4] = {-1560, 1560, -1560, 1560};
static TIM_HandleTypeDef * const encoders[4] = {&htim2, &htim3, &htim4, &htim1};
static uint32_t previousCount[4];
static float acceleration[4];
static float integralDuty[4];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void SetMotorEnablePwm(const Motor *motor, float dutyPermille)
{
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(motor->timer) + 1U;
  __HAL_TIM_SET_COMPARE(motor->timer, motor->channel, (uint32_t)(dutyPermille * period / 1000.0f));
}

/* 占空比的符号决定 IN1/IN2 电平，绝对值换算为 CCR。切换方向前先把 EN 占空比清零。 */
static void MotorWrite(uint32_t wheel, float duty)
{
  const Motor *motor = &motors[wheel];
  int8_t direction = (duty > 0.0f) - (duty < 0.0f);
  if (direction != outputDirection[wheel]) {
    __HAL_TIM_SET_COMPARE(motor->timer, motor->channel, 0);
    HAL_GPIO_WritePin(motor->in1Port, motor->in1Pin, direction > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(motor->in2Port, motor->in2Pin, direction < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    outputDirection[wheel] = direction;
  }

  SetMotorEnablePwm(motor, fabsf(duty));
}

/* 停止四轮，并记录各轮实际断开 PWM 的时刻，供换向等待使用。 */
static void StopMotors(uint32_t now)
{
  for (uint32_t i = 0; i < 4; ++i) {
    if (outputDirection[i] != 0) {
      offSince[i] = now;
      MotorWrite(i, 0);
    }
  }
}

/* 撤销当前遥控命令并停止四轮。停车时同时清除积分。 */
static void StopDrive(uint32_t now)
{
  commandActive = 0;
  StopMotors(now);
  for (uint32_t i = 0; i < 4; ++i) integralDuty[i] = 0;
}

/* 松手归零单独触发制动，重复收到零指令不会延长制动时间。 */
static void BrakeOnRelease(uint32_t now)
{
  uint8_t wasDriving = commandActive;
  StopDrive(now);
  if (!wasDriving || brakeActive) return;

  /* StopDrive 已把四路方向脚置低。L298N 双低时，EN 有效即动态制动。 */
  for (uint32_t i = 0; i < 4; ++i) SetMotorEnablePwm(&motors[i], BRAKE_DUTY_PERMILLE);
  brakeStartedMs = now;
  brakeActive = 1;
}

static void EndBrake(uint32_t now)
{
  for (uint32_t i = 0; i < 4; ++i) {
    SetMotorEnablePwm(&motors[i], 0);
    offSince[i] = now;
  }
  brakeActive = 0;
}

/* 解析带符号十进制字段，检查 int16 范围及指定的结束符。 */
static int ParseInt16(const char **cursor, int16_t *value, char delimiter)
{
  const char *p = *cursor;
  int negative = (*p == '-');
  if (negative || *p == '+') ++p;
  if (*p < '0' || *p > '9') return 0;

  int32_t number = 0;
  do {
    number = number * 10 + (*p++ - '0');
    if (number > 32767 + negative) return 0;
  } while (*p >= '0' && *p <= '9');
  if (*p != delimiter) return 0;

  *value = (int16_t)(negative ? -number : number);
  *cursor = p + (delimiter != '\0');
  return 1;
}

/* S 停车，J 为双摇杆，M 保留给原遥控。J 的转向字段是百分比。 */
static void ReadCommand(uint32_t now)
{
  frame[frameLength] = '\0';
  if (frameLength && frame[frameLength - 1U] == '\r') frame[--frameLength] = '\0';
  if (frame[0] == 'S' && frame[1] == '\0') {
    BrakeOnRelease(now);
    return;
  }

  int16_t vx, vy, rotation;
  uint8_t dualStick = frame[0] == 'J';
  const char *field = frame + 2;
  if ((!dualStick && frame[0] != 'M') || frame[1] != ',' ||
      !ParseInt16(&field, &vx, ',') || !ParseInt16(&field, &vy, ',') ||
      !ParseInt16(&field, &rotation, dualStick ? '\0' : ',') ||
      now - firstByteMs >= REMOTE_TIMEOUT_MS) return;
  if (dualStick) {
    if (vx < -100 || vx > 100 || vy < -100 || vy > 100 ||
        rotation < -100 || rotation > 100) return;
  } else if ((*field != '-' && (*field < '1' || *field > '8')) || field[1] != '\0') {
    return;
  }
  if (vx == 0 && vy == 0 && rotation == 0) {
    BrakeOnRelease(now);
    return;
  }

  /* 混合指令按左杆的平移模式选增益；原地转向只用转向组。 */
  WheelPidMode nextMode = PID_STRAIGHT;
  if (vy != 0) nextMode = vx == 0 ? PID_STRAFE : PID_DIAGONAL;
  else if (vx == 0 && rotation != 0) nextMode = PID_TURN;
  if (pidMode != nextMode) {
    pidMode = nextMode;
    for (uint32_t i = 0; i < 4; ++i) integralDuty[i] = 0;
  }

  /* O 型轮序 FL/FR/RL/RR。J 将转向杆量映射为单轮线速度目标。 */
  float turn = dualStick ? -TURN_WHEEL_MAX_MM_S * (rotation / 100.0f)
                         : -6.0f * rotation * (3.14159265f / 180.0f);
  wheelTarget[0] = vx + vy + turn;
  wheelTarget[1] = vx - vy - turn;
  wheelTarget[2] = vx - vy + turn;
  wheelTarget[3] = vx + vy - turn;
  /* 同时按同一比例缩放四轮目标，保持原来的行驶方向。 */
  float peak = 100.0f;
  for (uint32_t i = 0; i < 4; ++i) {
    if (fabsf(wheelTarget[i]) > peak) peak = fabsf(wheelTarget[i]);
  }
  for (uint32_t i = 0; i < 4; ++i) wheelTarget[i] *= 100.0f / peak;

  lastCommandMs = firstByteMs;
  commandActive = 1;
}

/* 每次轮询最多读一个字节。收到换行才处理整帧，串口错误和超长帧会停车。 */
static void PollBluetooth(uint32_t now)
{
  /* USART1，9600 8N1。读 SR 后读 DR 同时清除接收错误。 */
  uint32_t status = USART1->SR;
  uint32_t errors = status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE);
  if (!(status & USART_SR_RXNE) && !errors) return;
  uint8_t byte = (uint8_t)USART1->DR;
  if (errors || byte == 0) {
    discardLine = 1;
    StopDrive(now);
  } else if (byte == '\n') {
    if (!discardLine) ReadCommand(now);
    discardLine = 0;
    frameLength = 0;
  } else if (!discardLine) {
    if (frameLength >= sizeof(frame) - 1U) {
      discardLine = 1;
      StopDrive(now);
    } else {
      if (frameLength == 0) firstByteMs = now;
      frame[frameLength++] = (char)byte;
    }
  }
}

/* 用相邻两次计数的差和实测时间间隔求轮速，再求实测轮速变化率。 */
static void SampleEncoders(float dt)
{
  for (uint32_t i = 0; i < 4; ++i) {
    uint32_t count = __HAL_TIM_GET_COUNTER(encoders[i]);
    uint32_t delta = count - previousCount[i];
    /* TIM2 是 32 位，另外三个计数器是 16 位。差分按计数器宽度处理回绕。 */
    int32_t signedDelta = i == 0 ? (int32_t)delta : (int16_t)delta;
    previousCount[i] = count;

    float speed = 6.2831853f * signedDelta / (countsPerTurn[i] * dt);
    acceleration[i] = (speed - C1_WheelSpeed[i]) / dt;
    C1_WheelSpeed[i] = speed;
  }
}

static WheelPidGains ReadWheelGains(uint32_t i)
{
  switch (pidMode) {
  case PID_STRAFE: return C1_StrafePid[i];
  case PID_DIAGONAL: return C1_DiagonalPid[i];
  case PID_TURN: return C1_TurnPid[i];
  default: return (WheelPidGains){C1_WheelKp[i], C1_WheelKi, C1_WheelKd};
  }
}

/* 占空比由开环前馈和闭环修正相加，输出限定在目标方向的 0–100%。 */
static float WheelDuty(uint32_t i, float dt)
{
  float target = wheelTarget[i] / 40.0f; /* 轮半径 40 mm。 */
  if (target == 0) {
    integralDuty[i] = 0;
    return 0;
  }

  float minimum = target > 0 ? 0 : -PWM_LIMIT;
  float maximum = target > 0 ? PWM_LIMIT : 0;
  WheelPidGains gains = ReadWheelGains(i);
  float error = target - C1_WheelSpeed[i];
  float proportional = gains.kp * error;
  /* D 项使用实测轮速的变化率，避免目标突变直接冲击 D 项。 */
  float derivative = -gains.kd * acceleration[i];
  float increment = gains.ki * error * dt;
  if (gains.ki == 0) integralDuty[i] = 0;

  float base = wheelTarget[i] * (PWM_LIMIT / 100.0f) + proportional + derivative;
  float next = base + integralDuty[i] + increment;
  /* 饱和时只积累能让输出离开饱和区的积分。 */
  if ((next <= maximum || increment < 0) && (next >= minimum || increment > 0)) {
    integralDuty[i] += increment;
  }
  float duty = base + integralDuty[i];
  if (duty < minimum) return minimum;
  if (duty > maximum) return maximum;
  return duty;
}


/* 每 10 ms 检查指令是否过期。任一轮要反向时，四轮先断开 PWM 再等待滑停。 */
static void DriveTick(uint32_t now, float dt)
{
  SampleEncoders(dt);
  /* 制动期间保持方向脚双低，之后才允许执行最新有效的运动指令。 */
  if (brakeActive) {
    if (now - brakeStartedMs < BRAKE_DURATION_MS) return;
    EndBrake(now);
  }
  if (!commandActive || now - lastCommandMs >= REMOTE_TIMEOUT_MS) {
    StopDrive(now);
    return;
  }

  for (uint32_t i = 0; i < 4; ++i) {
    if (wheelTarget[i] * lastDirection[i] < 0 &&
        (outputDirection[i] != 0 || now - offSince[i] < REVERSAL_DELAY_MS)) {
      StopMotors(now);
      for (uint32_t i = 0; i < 4; ++i) integralDuty[i] = 0;
      return;
    }
  }

  for (uint32_t i = 0; i < 4; ++i) {
    float duty = WheelDuty(i, dt);
    if (duty == 0 && outputDirection[i] != 0) offSince[i] = now;
    MotorWrite(i, duty);
    if (outputDirection[i] != 0) lastDirection[i] = outputDirection[i];
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* 图二配置。开启 8 MHz HSE 晶振，主 PLL 继续由 HSI 提供时钟。 */
  RCC_OscInitTypeDef hse = {
    .OscillatorType = RCC_OSCILLATORTYPE_HSE,
    .HSEState = RCC_HSE_ON,
    .PLL = {.PLLState = RCC_PLL_NONE}
  };
  if (HAL_RCC_OscConfig(&hse) != HAL_OK) Error_Handler();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM9_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 启动前 CCR 为零。关闭比较值预装载，让停车时 CCR 清零立即生效。 */
  for (uint32_t i = 0; i < 4; ++i) {
    __HAL_TIM_DISABLE_OCxPRELOAD(motors[i].timer, motors[i].channel);
    if (HAL_TIM_PWM_Start(motors[i].timer, motors[i].channel) != HAL_OK) Error_Handler();
  }
  /* 启动四路编码器，并保存第一组计数作为差分起点。 */
  for (uint32_t i = 0; i < 4; ++i) {
    if (HAL_TIM_Encoder_Start(encoders[i], TIM_CHANNEL_ALL) != HAL_OK) Error_Handler();
    previousCount[i] = __HAL_TIM_GET_COUNTER(encoders[i]);
  }
  lastControlMs = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    /* 主循环收串口字节，按控制周期更新电机输出。 */
    PollBluetooth(now);
    uint32_t elapsed = now - lastControlMs;
    if (elapsed >= CONTROL_PERIOD_MS) {
      lastControlMs = now;
      DriveTick(now, elapsed * 0.001f);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* 故障时将本工程使用的 PWM 比较值归零，并立即刷新到定时器。 */
void MotorEmergencyOff(void)
{
  TIM5->CCR1 = 0;
  TIM5->CCR3 = 0;
  TIM5->CCR4 = 0;
  TIM9->CCR1 = 0;
  TIM9->EGR = TIM_EGR_UG;
  TIM5->EGR = TIM_EGR_UG;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  MotorEmergencyOff();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
