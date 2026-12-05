#include "drive.h"

#include <float.h>

#include "wheel.h"

static DriveMotorConfig motors[DRIVE_WHEEL_COUNT];
static uint8_t motor_initialized;
static uint8_t encoders_ready;
static uint8_t direct_pi;
static uint8_t drive_fault;
static uint8_t startup[DRIVE_WHEEL_COUNT];
static double startup_target[DRIVE_WHEEL_COUNT];
static uint32_t last_encoder_motion_ms[DRIVE_WHEEL_COUNT];
static double integral_duty[DRIVE_WHEEL_COUNT];
static uint32_t previous_count[DRIVE_WHEEL_COUNT];
static uint32_t previous_ms;
static int8_t last_direction[DRIVE_WHEEL_COUNT];
static uint8_t zero_output[DRIVE_WHEEL_COUNT];
static uint8_t stopped_samples[DRIVE_WHEEL_COUNT];
static uint32_t zero_since_ms[DRIVE_WHEEL_COUNT];
/* 【Watch 调参】各轮速度环 Kp、Ki，顺序为左前、右前、左后、右后。 */
volatile float c1_wheel_kp[DRIVE_WHEEL_COUNT];
volatile float c1_wheel_ki[DRIVE_WHEEL_COUNT];

#define STOPPED_SAMPLES_REQUIRED 3U
#define STARTUP_RAMP_MS 150U
#define ENCODER_MOTION_TIMEOUT_MS 300U

static uint8_t encoder_usable(uint32_t i)
{
    return motors[i].encoder != NULL && motors[i].counts_per_turn != 0;
}

static int64_t encoder_delta(uint32_t i, uint32_t count)
{
    /* 用计数器的满量程回绕恢复带符号增量，兼容 16/32 位定时器。 */
    uint32_t mask = __HAL_TIM_GET_AUTORELOAD(motors[i].encoder);
    uint32_t delta = (count - previous_count[i]) & mask;
    int64_t ticks = delta;
    if (delta > mask / 2U) ticks -= (int64_t)mask + 1;
    return ticks;
}

static void record_stopped_sample(uint32_t i, int64_t ticks)
{
    if (ticks == 0) {
        if (stopped_samples[i] < STOPPED_SAMPLES_REQUIRED) ++stopped_samples[i];
    } else {
        stopped_samples[i] = 0U;
    }
}

static uint8_t valid_speed(float speed)
{
    return speed > 0.0f && speed <= FLT_MAX;
}

static uint8_t valid_gain(float gain)
{
    return gain >= 0.0f && gain <= FLT_MAX;
}

static double pi_duty(uint32_t i, double target, double measured, uint32_t elapsed_ms)
{
    float kp = c1_wheel_kp[i];
    float ki = c1_wheel_ki[i];
    if (target == 0.0 || !valid_gain(kp) || !valid_gain(ki)) {
        integral_duty[i] = 0.0;
        return 0.0;
    }

    /* 超速时减小占空比；反向输出只有反向目标才允许。 */
    int sign = target > 0.0 ? 1 : -1;
    double error = sign * (target - measured);
    double p = kp * error;
    double limit = motors[i].pwm_limit_permille;
    double previous = sign * integral_duty[i];
    if (previous < 0.0 || ki == 0.0f) previous = 0.0;
    double integral = previous + ki * error * (elapsed_ms / 1000.0);
    if (integral < 0.0) integral = 0.0;
    if (integral > limit) integral = limit;
    /* 输出饱和时冻结继续推向饱和方向的积分。 */
    if (p + integral > limit && integral > previous) {
        integral = previous;
    }
    integral_duty[i] = sign * integral;
    double duty = p + integral;
    if (duty < 0.0) duty = 0.0;
    if (duty > limit) duty = limit;
    return sign * duty;
}

HAL_StatusTypeDef Motor_Init(const DriveMotorConfig config[DRIVE_WHEEL_COUNT])
{
    Motor_Stop();
    if (motor_initialized != 0U) {
        for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
            HAL_TIM_PWM_Stop(motors[i].motor.timer, motors[i].motor.channel);
        }
        motor_initialized = 0U;
    }

    if (config == NULL) {
        return HAL_ERROR;
    }

    direct_pi = config[0].max_rad_s == 0.0f;
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        const DriveMotorConfig *motor = &config[i];
        if (config[i].motor.timer == NULL ||
            config[i].motor.in1_port == NULL ||
            config[i].motor.in2_port == NULL) {
            return HAL_ERROR;
        }
        if (direct_pi != 0U) {
            if (motor->max_rad_s != 0.0f || motor->encoder == NULL || motor->counts_per_turn == 0 ||
                !valid_gain(motor->feedback_gain) || !valid_gain(motor->integral_gain) ||
                motor->pwm_limit_permille == 0U || motor->pwm_limit_permille > 1000U) {
                return HAL_ERROR;
            }
        } else if (!valid_speed(motor->max_rad_s) ||
                   ((motor->feedback_gain == 0.0f) != (config[0].feedback_gain == 0.0f)) ||
                   (motor->feedback_gain != 0.0f &&
                    (!valid_speed(motor->feedback_gain) || motor->encoder == NULL ||
                     motor->counts_per_turn == 0))) {
            return HAL_ERROR;
        }
    }

    encoders_ready = 1U;
    drive_fault = 0U;
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        motors[i] = config[i];
        last_direction[i] = 0;
        zero_output[i] = 0U;
        startup[i] = 0U;
        c1_wheel_kp[i] = config[i].feedback_gain;
        c1_wheel_ki[i] = config[i].integral_gain;
        integral_duty[i] = 0.0;
        if (config[i].encoder == NULL || config[i].counts_per_turn == 0) {
            encoders_ready = 0U;
        }
    }

    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        if (MotorDriver_Start(&motors[i].motor) != HAL_OK) {
            for (uint32_t j = 0; j < DRIVE_WHEEL_COUNT; ++j) {
                MotorDriver_SetDuty(&motors[j].motor, 0);
                if (j < i) {
                    (void)HAL_TIM_PWM_Stop(motors[j].motor.timer,
                                           motors[j].motor.channel);
                }
            }
            motor_initialized = 0U;
            return HAL_ERROR;
        }
    }

    motor_initialized = 1U;
    Motor_Stop();
    return HAL_OK;
}

void Motor_Stop(void)
{
    FL_AngleVelDes = 0.0f;
    FR_AngleVelDes = 0.0f;
    RL_AngleVelDes = 0.0f;
    RR_AngleVelDes = 0.0f;

    if (motor_initialized != 0U) {
        uint32_t now = HAL_GetTick();
        uint8_t new_sample = (uint32_t)(now - previous_ms) != 0U;
        for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
            integral_duty[i] = 0.0;
            MotorDriver_SetDuty(&motors[i].motor, 0);
            uint8_t was_zero = zero_output[i];
            if (was_zero == 0U) {
                zero_output[i] = 1U;
                zero_since_ms[i] = now;
                stopped_samples[i] = 0U;
            }
            /* A duplicate STOP must leave the next encoder sample intact. */
            if (encoder_usable(i) && (was_zero == 0U || new_sample != 0U)) {
                uint32_t count = __HAL_TIM_GET_COUNTER(motors[i].encoder);
                if (was_zero != 0U) {
                    record_stopped_sample(i, encoder_delta(i, count));
                }
                previous_count[i] = count;
            }
        }
        previous_ms = now;
    }
}

void Motor_ApplyWheelTargets(void)
{
    if (motor_initialized == 0U || drive_fault != 0U) {
        Motor_Stop();
        return;
    }

    const float targets[DRIVE_WHEEL_COUNT] = {
        FL_AngleVelDes, FR_AngleVelDes, RL_AngleVelDes, RR_AngleVelDes
    };
    double peak = 0.0;
    uint8_t all_zero = 1U;
    uint8_t feedback_active = direct_pi;
    float gains[DRIVE_WHEEL_COUNT] = {0};

    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        float target = targets[i];
        if (!(target == target) || target > FLT_MAX || target < -FLT_MAX) {
            Motor_Stop();
            return;
        }
        if (target != 0.0f) all_zero = 0U;
        if (direct_pi != 0U) continue;
        float gain = c1_wheel_kp[i];
        if (encoders_ready != 0U && valid_speed(gain)) {
            gains[i] = gain;
            feedback_active = 1U;
        }
        double demand = (double)target / (double)motors[i].max_rad_s;
        if (demand < 0.0) {
            demand = -demand;
        }
        if (demand > peak) {
            peak = demand;
        }
    }

    /* A zero target must stop now, even if the tick has not advanced yet. */
    if (all_zero != 0U) {
        Motor_Stop();
        return;
    }

    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms = now - previous_ms;
    if (feedback_active != 0U && elapsed_ms > 20U) {
        /* A missed control cycle can make the encoder delta ambiguous. */
        Motor_Stop();
        return;
    }
    if (feedback_active != 0U && elapsed_ms == 0U) return;
    if (direct_pi != 0U) {
        for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
            /* Stop as a chassis while any wheel is waiting to reverse. */
            if (targets[i] * last_direction[i] < 0.0f &&
                (zero_output[i] == 0U || motors[i].reversal_delay_ms == 0U ||
                 (uint32_t)(now - zero_since_ms[i]) < motors[i].reversal_delay_ms ||
                 stopped_samples[i] < STOPPED_SAMPLES_REQUIRED ||
                 encoder_delta(i, __HAL_TIM_GET_COUNTER(motors[i].encoder)) != 0)) {
                Motor_Stop();
                return;
            }
        }
    }
    previous_ms = now;
    /* 任一轮达到标定上限时同时缩放四轮，保留原运动方向。 */
    double scale = peak > 1.0 ? 1.0 / peak : 1.0;
    for (uint32_t i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        double requested = targets[i] * scale;
        double corrected = requested;
        double duty = 0.0;
        int64_t ticks = 0;
        if (encoder_usable(i) && elapsed_ms != 0U) {
            uint32_t count = __HAL_TIM_GET_COUNTER(motors[i].encoder);
            ticks = encoder_delta(i, count);
            previous_count[i] = count;
            if (zero_output[i] != 0U) record_stopped_sample(i, ticks);
            if (direct_pi != 0U || gains[i] != 0.0f) {
                /* 2π × 1000 将圈/毫秒换成 rad/s。 */
                double measured = ticks * 6283.185307179586 /
                                  ((double)motors[i].counts_per_turn * elapsed_ms);
                if (direct_pi != 0U) {
                    if (zero_output[i] == 0U) {
                        if (ticks != 0) {
                            last_encoder_motion_ms[i] = now;
                            startup[i] = 0U;
                        } else if ((uint32_t)(now - last_encoder_motion_ms[i]) >= ENCODER_MOTION_TIMEOUT_MS) {
                            drive_fault = 1U;
                            Motor_Stop();
                            return;
                        }
                    }
                    duty = pi_duty(i, requested, measured, elapsed_ms);
                } else {
                    corrected += gains[i] * (requested - measured);
                }
            }
        }
        if (direct_pi == 0U) duty = corrected / motors[i].max_rad_s * 1000.0;
        if (duty > 1000.0) duty = 1000.0;
        if (duty < -1000.0) duty = -1000.0;
        if (requested == 0.0) duty = 0.0;
        int32_t duty_command = (int32_t)duty;
        if (direct_pi != 0U && duty_command == 0 && duty != 0.0) {
            duty_command = duty > 0.0 ? 1 : -1;
        }
        int8_t direction = duty_command > 0 ? 1 : duty_command < 0 ? -1 : 0;
        /* 反向前先切断输出，随后用编码器静止采样或已标定延时判定放行。 */
        if (direct_pi == 0U && direction != 0 && last_direction[i] != 0 && direction != last_direction[i]) {
            if (zero_output[i] == 0U) {
                integral_duty[i] = 0.0;
                MotorDriver_SetDuty(&motors[i].motor, 0);
                zero_output[i] = 1U;
                zero_since_ms[i] = now;
                stopped_samples[i] = 0U;
                if (encoder_usable(i)) {
                    previous_count[i] = __HAL_TIM_GET_COUNTER(motors[i].encoder);
                }
                continue;
            }
            uint8_t stopped = encoder_usable(i)
                ? stopped_samples[i] >= STOPPED_SAMPLES_REQUIRED
                : motors[i].reversal_delay_ms != 0U &&
                  (uint32_t)(now - zero_since_ms[i]) >= motors[i].reversal_delay_ms;
            if (!stopped) {
                integral_duty[i] = 0.0;
                MotorDriver_SetDuty(&motors[i].motor, 0);
                continue;
            }
        }
        if ((direction == 0 || duty == 0.0) && zero_output[i] == 0U) {
            zero_output[i] = 1U;
            zero_since_ms[i] = now;
            stopped_samples[i] = 0U;
        }
        if (direct_pi != 0U && direction != 0) {
            double magnitude = direction * requested;
            if (zero_output[i] != 0U) {
                last_encoder_motion_ms[i] = now;
                startup[i] = 1U;
            } else if (magnitude < startup_target[i]) {
                /* A smaller command must take effect before the wheel moves. */
                startup[i] = 0U;
            }
            startup_target[i] = magnitude;
            if (startup[i] != 0U) {
                uint32_t age = now - last_encoder_motion_ms[i];
                if (age > STARTUP_RAMP_MS) age = STARTUP_RAMP_MS;
                int32_t floor = (int32_t)(motors[i].pwm_limit_permille * age / STARTUP_RAMP_MS);
                if (direction * duty_command < floor) duty_command = direction * floor;
            }
        }
        MotorDriver_SetDuty(&motors[i].motor, duty_command);
        if (direction != 0) last_direction[i] = direction;
        zero_output[i] = direction == 0 ? 1U : 0U;
    }
}
