#ifndef C1_BENCH_GLUE_H
#define C1_BENCH_GLUE_H

#include "wheel.h"
#include "drive.h"

typedef struct {
    Wheel_DataTypedef geometry;
    /* Full-duty calibrated wheel speed in rad/s, order FL, FR, RL, RR. */
    float max_rad_s[DRIVE_WHEEL_COUNT];
    uint32_t remote_timeout_ms;
    int32_t counts_per_turn[DRIVE_WHEEL_COUNT];
    float feedback_gain;
    /* Calibrated zero-output delay for wheels without a usable encoder. */
    uint32_t reversal_delay_ms[DRIVE_WHEEL_COUNT];
} C1_BenchConfig;

/* Call only after CubeMX GPIO, TIM5, and USART1 initialization. */
HAL_StatusTypeDef C1_Bench_Init(const C1_BenchConfig *config);

#endif
