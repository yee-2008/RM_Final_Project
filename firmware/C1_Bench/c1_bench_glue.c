#include "c1_bench_glue.h"

#include "main.h"
#include "main_template.h"
#include "tim.h"
#include "usart.h"

HAL_StatusTypeDef C1_Bench_Init(const C1_BenchConfig *config)
{
    if (config == NULL ||
        config->remote_timeout_ms == 0U ||
        !Wheel_GeometryValid(&config->geometry) ||
        htim5.Instance != TIM5 || htim9.Instance != TIM9 ||
        huart1.Instance != USART1) {
        Motor_Stop();
        return HAL_ERROR;
    }

    const MotorDriver motors[DRIVE_WHEEL_COUNT] = {
        {&htim5, TIM_CHANNEL_1, FL_IN1_GPIO_Port, FL_IN1_Pin, FL_IN2_GPIO_Port, FL_IN2_Pin},
        {&htim9, TIM_CHANNEL_1, FR_IN1_GPIO_Port, FR_IN1_Pin, FR_IN2_GPIO_Port, FR_IN2_Pin},
        {&htim5, TIM_CHANNEL_3, RL_IN1_GPIO_Port, RL_IN1_Pin, RL_IN2_GPIO_Port, RL_IN2_Pin},
        {&htim5, TIM_CHANNEL_4, RR_IN1_GPIO_Port, RR_IN1_Pin, RR_IN2_GPIO_Port, RR_IN2_Pin}
    };

    float full_command = (float)config->full_command_mm_s / config->geometry.Radius;
    if (Motor_Init(motors, full_command, config->pwm_limit_permille, config->reversal_delay_ms) != HAL_OK) {
        Motor_Stop();
        return HAL_ERROR;
    }

    Wheel_Data = config->geometry;
    App_Init(config->remote_timeout_ms);
    return HAL_OK;
}
