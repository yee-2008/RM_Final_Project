#ifndef DRIVE_H
#define DRIVE_H

#include "actuators.h"

#define DRIVE_WHEEL_COUNT 4U

/* Keil Watch gains, in front-left, front-right, rear-left, rear-right order. */
extern volatile float c1_wheel_kp[DRIVE_WHEEL_COUNT];
extern volatile float c1_wheel_ki[DRIVE_WHEEL_COUNT];

typedef struct {
    MotorDriver motor;
    /* Full-duty wheel speed in rad/s. Set to 0 on all wheels for direct PI. */
    float max_rad_s;
    TIM_HandleTypeDef *encoder;
    int32_t counts_per_turn; /* Signed quadrature counts per wheel revolution. */
    float feedback_gain; /* Direct PI: PWM permille per rad/s. Otherwise dimensionless. */
    uint32_t reversal_delay_ms; /* Calibrated zero-output delay; 0 locks open-loop reversal. */
    float integral_gain; /* Direct PI: PWM permille per rad of accumulated error. */
    uint16_t pwm_limit_permille; /* Direct PI output limit, 1 to 1000. */
} DriveMotorConfig;

/* Config order: front-left, front-right, rear-left, rear-right. */
HAL_StatusTypeDef Motor_Init(const DriveMotorConfig config[DRIVE_WHEEL_COUNT]);
void Motor_Stop(void);
void Motor_ApplyWheelTargets(void);

#endif
