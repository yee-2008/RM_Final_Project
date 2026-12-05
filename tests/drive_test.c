#include <assert.h>
#include "drive.h"
#include "wheel.h"

float FL_AngleVelDes, FR_AngleVelDes, RL_AngleVelDes, RR_AngleVelDes;
static uint32_t now;
static int32_t duty[4];

uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t, uint32_t c)
{
    (void)t; (void)c;
    return HAL_OK;
}
HAL_StatusTypeDef MotorDriver_Start(const MotorDriver *m)
{
    (void)m;
    return HAL_OK;
}
void MotorDriver_SetDuty(const MotorDriver *m, int32_t value)
{
    duty[m->channel] = value;
}

int main(void)
{
    GPIO_TypeDef gpio = {0};
    TIM_HandleTypeDef timer[4] = {{0}};
    DriveMotorConfig config[4] = {0};
    now = UINT32_MAX - 4;
    for (unsigned i = 0; i < 4; ++i) {
        timer[i].arr = i == 0 ? UINT32_MAX : UINT16_MAX;
        timer[i].cnt = i < 2 ? timer[i].arr - 4 : 4;
        config[i].motor = (MotorDriver){&timer[i], i, &gpio, 1, &gpio, 2};
        config[i].encoder = &timer[i];
        config[i].max_rad_s = 20;
        config[i].feedback_gain = 1;
        config[i].counts_per_turn = i == 2 ? -1000 : 1000;
    }
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = FR_AngleVelDes = RL_AngleVelDes = 10;
    RR_AngleVelDes = -10;
    for (unsigned i = 0; i < 4; ++i)
        timer[i].cnt = i < 2 ? 5 : timer[i].arr - 5;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 685 && duty[1] == 685 && duty[2] == 685 && duty[3] == -685);
    Motor_ApplyWheelTargets();
    assert(duty[0] == 685);
    now += 21;
    Motor_ApplyWheelTargets();
    for (unsigned i = 0; i < 4; ++i) assert(duty[i] == 0);
    now += 10;
    FL_AngleVelDes = 40;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 1000 && duty[1] == 0);
    FL_AngleVelDes = 0;
    Motor_ApplyWheelTargets();
    for (unsigned i = 0; i < 4; ++i) assert(duty[i] == 0);
    assert(FL_AngleVelDes == 0);
    Motor_Stop();
    assert(duty[0] == 0 && FL_AngleVelDes == 0);
    config[1].counts_per_turn = 0;
    assert(Motor_Init(config) == HAL_ERROR);
    for (unsigned i = 0; i < 4; ++i) config[i].feedback_gain = 0;
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500);
    c1_wheel_kp[0] = 1.0f;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500); /* Missing encoder calibration keeps open-loop output. */

    config[1].counts_per_turn = 1000;
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = FR_AngleVelDes = 10;
    timer[0].cnt += 40;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500 && duty[1] == 500);
    c1_wheel_kp[0] = 1.0f;
    timer[0].cnt += 10;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 685 && duty[1] == 500);
    c1_wheel_kp[0] = 0.0f;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500 && duty[1] == 500);

    /* A reverse request drops EN and waits for three still encoder samples. */
    c1_wheel_kp[0] = 0.0f;
    FL_AngleVelDes = -10;
    timer[0].cnt += 5;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);
    for (unsigned i = 0; i < 5; ++i) {
        Motor_ApplyWheelTargets();
        assert(duty[0] == 0);
    }
    for (unsigned i = 0; i < 2; ++i) {
        now += 10;
        Motor_ApplyWheelTargets();
        assert(duty[0] == 0);
    }
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == -500);

    /* A repeated STOP in the same tick must not hide encoder movement. */
    Motor_Stop();
    now += 10;
    Motor_Stop();
    now += 10;
    Motor_Stop();
    timer[0].cnt += 1;
    Motor_Stop();
    FL_AngleVelDes = 10;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);
    for (unsigned i = 0; i < 2; ++i) {
        now += 10;
        Motor_ApplyWheelTargets();
        assert(duty[0] == 0);
    }
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500);

    /* Open-loop reversal waits the calibrated zero-output delay. */
    for (unsigned i = 0; i < 4; ++i) {
        config[i].encoder = NULL;
        config[i].counts_per_turn = 0;
        config[i].reversal_delay_ms = 30;
    }
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 10;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500);
    FL_AngleVelDes = -10;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);
    now += 29;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);
    now += 1;
    Motor_ApplyWheelTargets();
    assert(duty[0] == -500);

    /* No encoder and no calibrated delay means reversal stays locked out. */
    for (unsigned i = 0; i < 4; ++i) config[i].reversal_delay_ms = 0;
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 10;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500);
    FL_AngleVelDes = -10;
    now += 10;
    Motor_ApplyWheelTargets();
    now += 100;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);

    /* Feedback may reverse computed duty even while the target stays positive. */
    for (unsigned i = 0; i < 4; ++i) {
        config[i].encoder = &timer[i];
        config[i].counts_per_turn = 1000;
        config[i].reversal_delay_ms = 0;
    }
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 10;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 500);
    c1_wheel_kp[0] = 10.0f;
    timer[0].cnt += 100;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] >= 0);

    /* Direct PI needs signed encoder counts and a PWM limit, not max_rad_s. */
    for (unsigned i = 0; i < 4; ++i) {
        config[i].max_rad_s = 0.0f;
        config[i].feedback_gain = 50.0f;
        config[i].integral_gain = 100.0f;
        config[i].pwm_limit_permille = 120;
    }
    config[0].counts_per_turn = 0;
    assert(Motor_Init(config) == HAL_ERROR);
    config[0].counts_per_turn = -1000;
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 2;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 102 && duty[1] == 0);
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 104);
    timer[0].cnt -= 10;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0); /* Overspeed releases PWM without reversing. */

    Motor_Stop();
    FL_AngleVelDes = 20;
    for (unsigned i = 0; i < 10; ++i) {
        now += 10;
        Motor_ApplyWheelTargets();
        assert(duty[0] == 120);
    }
    FL_AngleVelDes = 1;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 51); /* No windup while capped. */
    FL_AngleVelDes = -2;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);
    for (unsigned i = 0; i < 10; ++i) {
        FL_AngleVelDes = -2;
        FR_AngleVelDes = 2;
        now += 10;
        Motor_ApplyWheelTargets();
        assert(duty[0] == 0 && duty[1] == 0);
    }

    /* An encoder full of zero samples is insufficient on its own. */
    config[0].reversal_delay_ms = 50;
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 2;
    now += 10;
    Motor_ApplyWheelTargets();
    FL_AngleVelDes = -2;
    for (unsigned i = 0; i < 5; ++i) {
        FL_AngleVelDes = -2;
        now += 10;
        Motor_ApplyWheelTargets();
        assert(duty[0] == 0);
    }
    FL_AngleVelDes = -2;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == -102);
    now += 21;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0 && FL_AngleVelDes == 0);
    FL_AngleVelDes = -2;
    c1_wheel_ki[0] = 0;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == -100);

    /* Small nonzero commands get a bounded ramp. A frozen encoder latches STOP. */
    config[0].integral_gain = 0.0f;
    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 0.01f;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 1);
    for (unsigned i = 0; i < 15; ++i) {
        now += 10;
        Motor_ApplyWheelTargets();
    }
    assert(duty[0] == 120);
    for (unsigned i = 0; i < 15; ++i) {
        now += 10;
        Motor_ApplyWheelTargets();
    }
    for (unsigned i = 0; i < 4; ++i) assert(duty[i] == 0);
    FL_AngleVelDes = 2;
    now += 10;
    Motor_ApplyWheelTargets();
    assert(duty[0] == 0);

    assert(Motor_Init(config) == HAL_OK);
    FL_AngleVelDes = 1;
    now += 10;
    Motor_ApplyWheelTargets();
    for (unsigned i = 0; i < 35; ++i) {
        --timer[0].cnt;
        now += 10;
        Motor_ApplyWheelTargets();
        assert(duty[0] == 18);
    }
    return 0;
}
