#ifndef C1_BENCH_GLUE_H
#define C1_BENCH_GLUE_H

#include "wheel.h"
#include "drive.h"

typedef struct {
    Wheel_DataTypedef geometry;
    uint32_t remote_timeout_ms;
    uint16_t full_command_mm_s;
    uint16_t pwm_limit_permille;
    uint32_t reversal_delay_ms;
} C1_BenchConfig;

/* Call only after CubeMX GPIO, TIM5, and USART1 initialization. */
HAL_StatusTypeDef C1_Bench_Init(const C1_BenchConfig *config);

#endif
