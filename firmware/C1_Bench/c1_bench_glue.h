#ifndef C1_BENCH_GLUE_H
#define C1_BENCH_GLUE_H

#include "wheel.h"
#include "drive.h"

typedef struct {
    Wheel_DataTypedef geometry;
    uint32_t remote_timeout_ms;
    int32_t counts_per_turn[DRIVE_WHEEL_COUNT];
    float wheel_kp;
    float wheel_ki;
    uint16_t pwm_limit_permille;
    uint32_t reversal_delay_ms[DRIVE_WHEEL_COUNT];
} C1_BenchConfig;

/* Call only after CubeMX GPIO, TIM5, and USART1 initialization. */
HAL_StatusTypeDef C1_Bench_Init(const C1_BenchConfig *config);

#endif
