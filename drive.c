#include "drive.h"

#include <math.h>
#include "wheel.h"

typedef struct {
    int8_t direction;
    uint8_t powered;
    uint32_t off_since_ms;
} WheelOutput;

static MotorDriver motors[DRIVE_WHEEL_COUNT];
static WheelOutput outputs[DRIVE_WHEEL_COUNT];
static uint8_t ready;
static float full_command_rad_s;
static uint16_t pwm_limit;
static uint32_t reversal_delay_ms;

HAL_StatusTypeDef Motor_Init(const MotorDriver config[DRIVE_WHEEL_COUNT],
                            float full_command, uint16_t limit, uint32_t reversal_delay)
{
    if (ready || !config || !isfinite(full_command) || full_command <= 0.0f ||
        limit == 0U || limit > 1000U || reversal_delay == 0U) {
        return HAL_ERROR;
    }

    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        if (!config[i].timer || !config[i].in1_port || !config[i].in2_port) return HAL_ERROR;
    }
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        motors[i] = config[i];
        if (MotorDriver_Start(&motors[i]) != HAL_OK) {
            while (i > 0U) {
                --i;
                (void)HAL_TIM_PWM_Stop(motors[i].timer, motors[i].channel);
            }
            return HAL_ERROR;
        }
    }

    full_command_rad_s = full_command;
    pwm_limit = limit;
    reversal_delay_ms = reversal_delay;
    ready = 1U;
    Motor_Stop();
    return HAL_OK;
}

static void WriteWheel(uint32_t wheel, int32_t duty, uint32_t now)
{
    WheelOutput *output = &outputs[wheel];
    MotorDriver_SetDuty(&motors[wheel], duty);
    if (duty != 0) {
        output->direction = duty > 0 ? 1 : -1;
        output->powered = 1U;
    } else if (output->powered) {
        output->off_since_ms = now;
        output->powered = 0U;
    }
}

void Motor_Stop(void)
{
    FL_AngleVelDes = FR_AngleVelDes = RL_AngleVelDes = RR_AngleVelDes = 0.0f;
    if (!ready) return;

    uint32_t now = HAL_GetTick();
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        WriteWheel(i, 0, now);
    }
}

void Motor_ApplyWheelTargets(void)
{
    if (!ready) {
        Motor_Stop();
        return;
    }

    const float targets[DRIVE_WHEEL_COUNT] = {
        FL_AngleVelDes, FR_AngleVelDes, RL_AngleVelDes, RR_AngleVelDes
    };
    float peak = full_command_rad_s;
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        if (!isfinite(targets[i])) {
            Motor_Stop();
            return;
        }
        float magnitude = fabsf(targets[i]);
        if (magnitude > peak) peak = magnitude;
    }

    uint32_t now = HAL_GetTick();
    int32_t duty[DRIVE_WHEEL_COUNT];
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        duty[i] = (int32_t)((targets[i] / peak) * pwm_limit);
        /* Wait with all four outputs off so a partial reversal cannot move the chassis. */
        if (duty[i] * outputs[i].direction < 0 &&
            (outputs[i].powered ||
             (uint32_t)(now - outputs[i].off_since_ms) < reversal_delay_ms)) {
            Motor_Stop();
            return;
        }
    }
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        WriteWheel(i, duty[i], now);
    }
}
