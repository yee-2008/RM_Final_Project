#include <assert.h>
#include "orient.h"
#include "wheel.h"

static unsigned pins[3];

int HAL_GPIO_ReadPin(int port, int mask)
{
    return (pins[port] & mask) != 0;
}

int main(void)
{
    Robot_To_Wheel(100, 0, 0);
    assert(FL_AngleVelDes == 0);
    Wheel_Data = (Wheel_DataTypedef){200, 180, 30, -1};
    c1_line_tune.forward_mm_s = 120;
    pins[0] = 1U << 8;
    autoControl();
    assert(FL_AngleVelDes == 0); /* Watch cannot enable an unconfigured controller. */
    OrientConfigure(120, 30, 10, 2);
    OrientInit();

    pins[0] = 7U << 13;
    autoControl();
    assert(orient_state == TURNRIGHT && FL_AngleVelDes * FR_AngleVelDes < 0);
    pins[0] = 1U << 8;
    autoControl();
    assert(orient_state == STRAIGHT && FL_AngleVelDes != FR_AngleVelDes);
    pins[0] = 1 | (1U << 7) | (1U << 15);
    autoControl();
    assert(orient_state == CROSSLINE && FL_AngleVelDes == 4);
    pins[2] = 3 | (1U << 11);
    autoControl();
    assert(orient_state == END && FL_AngleVelDes == 0);
    pins[0] = pins[2] = 0;
    autoControl();
    assert(orient_state == END);

    OrientInit();
    pins[2] = 1;
    float errors[2];
    GetPosition(errors);
    assert(errors[0] == FAIL && errors[1] == FAIL);
    pins[2] = 0;
    autoControl();
    assert(orient_state == LOSE && RR_AngleVelDes == 0);

    OrientConfigure(0, 0, 0, 0);
    OrientInit();
    pins[0] = 1U << 8;
    pins[2] = 1U;
    c1_line_tune.forward_mm_s = 120;
    c1_line_tune.turn_deg_s = 30;
    autoControl();
    assert(FL_AngleVelDes == 4 && FR_AngleVelDes == 4);
    c1_line_tune.lateral.kp = 20;
    autoControl();
    assert(FL_AngleVelDes < 4 && FR_AngleVelDes > 4);
    c1_line_tune.lateral.kp = 0;
    c1_line_tune.lateral.ki = 20;
    autoControl();
    float first_integral = FL_AngleVelDes;
    autoControl();
    assert(first_integral < 4 && FL_AngleVelDes < first_integral);
    c1_line_tune.lateral.ki = 0;
    c1_line_tune.lateral.kd = 20;
    pins[0] = 1U << 10;
    autoControl();
    assert(FL_AngleVelDes > 4 && FR_AngleVelDes < 4);
    c1_line_tune.lateral.kd = 0;
    c1_line_tune.yaw.kp = 10;
    autoControl();
    assert(FL_AngleVelDes != FR_AngleVelDes);
    c1_line_tune.turn_deg_s = 0;
    autoControl();
    assert(FL_AngleVelDes == 4 && FR_AngleVelDes == 4);
}
