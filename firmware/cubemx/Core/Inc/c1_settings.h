#ifndef C1_SETTINGS_H
#define C1_SETTINGS_H

/* 启用前填好对应的实车标定值。四轮顺序为左前、右前、左后、右后。 */
#define C1_ENABLE_DRIVE 0
#define C1_ENABLE_ARM   0
#define C1_ENABLE_LINE  0
#define C1_REMOTE_TIMEOUT_MS 250U  /* Tablet repeats frames every 50 ms. */

#if C1_ENABLE_DRIVE
#include "c1_bench_glue.h"
static const C1_BenchConfig chassis = {
    .geometry = {.Wheelbase = 190, .Track = 0, .Radius = 0, .Sign = 1}, /* O layout. */
    .max_rad_s = {0, 0, 0, 0}, /* 各轮满占空比时的实测角速度，rad/s。 */
    .counts_per_turn = {0, 0, 0, 0}, /* 各轮向前转一圈时编码器计数的带符号变化量。 */
    /* 【调参】遥控和循迹共用的轮速 Kp 初值。先标定编码器；0 表示开环，仅有 P 项。 */
    .feedback_gain = 0.0f,
    .reversal_delay_ms = {0, 0, 0, 0}, /* 0 locks reversal without calibrated encoders. */
    .remote_timeout_ms = C1_REMOTE_TIMEOUT_MS
};
#endif

#if C1_ENABLE_ARM
#include "arm.h"
#include "tim.h"
/* timer/channel, min_us, max_us, initial_us, signed step_us per 10 ms */
static const ArmJoint arm_joints[ARM_JOINT_COUNT] = {
    [ARM_BASE]  = {{&htim10, TIM_CHANNEL_1, 0, 0}, 0, 0},
    [ARM_WRIST] = {{&htim11, TIM_CHANNEL_1, 0, 0}, 0, 0},
    [ARM_LIFT]  = {{&htim12, TIM_CHANNEL_1, 0, 0}, 0, 0},
    [ARM_GRIP]  = {{&htim12, TIM_CHANNEL_2, 0, 0}, 0, 0}
};
#endif

#if C1_ENABLE_LINE
#if !C1_ENABLE_DRIVE
#error "Line tracking requires a calibrated drive"
#endif
/* 【调参】循迹速度和 Kp 初值。Ki、Kd 初值在 orient.c 的 OrientConfigure()。 */
#define C1_LINE_FORWARD_MM_S 0.0f /* 前进速度及横移纠偏限幅，mm/s。 */
#define C1_LINE_TURN_DEG_S   0.0f /* 转向速度及航向纠偏限幅，deg/s。 */
#define C1_LINE_LATERAL_GAIN 0.0f /* 横向 Kp，每单位循迹偏差对应的横移速度。 */
#define C1_LINE_YAW_GAIN     0.0f /* 航向 Kp，每单位循迹偏差对应的角速度。 */
#endif

#endif
