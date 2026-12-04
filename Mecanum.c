/* 麦轮运动学。车体前、左分别为 +X、+Y，逆时针为正。
 * 几何单位为 mm，车体速度用 mm/s 和 deg/s，轮速用 rad/s。单轮朝前滚动为正。 */
#include "wheel.h"

#define PI 3.1416f

float FL_AngleVelDes;   // 左前轮期望角速度，rad/s
float FR_AngleVelDes;   // 右前轮期望角速度，rad/s
float RL_AngleVelDes;   // 左后轮期望角速度，rad/s
float RR_AngleVelDes;   // 右后轮期望角速度，rad/s

float Robot_Vx;
float Robot_Vy;
float Robot_AngleVel; 
Wheel_DataTypedef Wheel_Data;

int Wheel_GeometryValid(const Wheel_DataTypedef *geometry)
{
    /* O 型轴距等于轮距时，当前解算的旋转项为零。 */
    return geometry->Wheelbase && geometry->Track && geometry->Radius &&
           (geometry->Sign == 1 || geometry->Sign == -1) &&
           !(geometry->Sign == 1 && geometry->Wheelbase == geometry->Track);
}

void Robot_To_Wheel(float Vx, float Vy, float AngleVel)
{
    /* 几何参数：半轴距 a、半轮距 b、轮半径 R，统一为 float */
    float a = Wheel_Data.Wheelbase / 2.0f;   // mm
    float b = Wheel_Data.Track     / 2.0f;   // mm
    float R = (float)Wheel_Data.Radius;      // mm

    if (!Wheel_GeometryValid(&Wheel_Data)) {
        FL_AngleVelDes = FR_AngleVelDes = RL_AngleVelDes = RR_AngleVelDes = 0;
        return;
    }

    /* 输入速度转为 float，角速度 deg/s -> rad/s */
    float w  = (float)AngleVel * PI / 180.0f; // rad/s，逆时针为正

    /* 归一化符号：s_FL = s_RR = Sign，s_FR = s_RL = -Sign */
    float s = (float)Wheel_Data.Sign;

    /* 单轮线速度（mm/s）：v_i = vx + s_i*vy + w*(s_i*x_i - y_i)
     * FL: x=+a, y=+b, s_i=+s
     * FR: x=+a, y=-b, s_i=-s
     * RL: x=-a, y=+b, s_i=-s
     * RR: x=-a, y=-b, s_i=+s
     */
    float v_FL = Vx + ( s)*Vy + w*(( s)*( a) - ( b));
    float v_FR = Vx + (-s)*Vy + w*((-s)*( a) - (-b));
    float v_RL = Vx + (-s)*Vy + w*((-s)*(-a) - ( b));
    float v_RR = Vx + ( s)*Vy + w*(( s)*(-a) - (-b));

    /* 线速度 -> 轮角速度（rad/s），保存到全局变量 */
    FL_AngleVelDes = v_FL / R;
    FR_AngleVelDes = v_FR / R;
    RL_AngleVelDes = v_RL / R;
    RR_AngleVelDes = v_RR / R;
}

void Wheel_To_Robot(float FL_AngleVelFB, float FR_AngleVelFB, float RL_AngleVelFB, float RR_AngleVelFB)
{
    float a = Wheel_Data.Wheelbase / 2.0f;   // mm
    float b = Wheel_Data.Track     / 2.0f;   // mm
    float R = (float)Wheel_Data.Radius;      // mm
    float s = (float)Wheel_Data.Sign;        // O型=+1，X型=-1

    if (!Wheel_GeometryValid(&Wheel_Data)) {
        Robot_Vx = Robot_Vy = Robot_AngleVel = 0.0f;
        return;
    }
    /* 已排除旋转退化的几何配置。 */
    float rot_den = s * a - b;

    /* 车体线速度，mm/s */
    Robot_Vx = R * 0.25f * (FL_AngleVelFB + FR_AngleVelFB + RL_AngleVelFB + RR_AngleVelFB);

    Robot_Vy = R * s * 0.25f * (FL_AngleVelFB - FR_AngleVelFB - RL_AngleVelFB + RR_AngleVelFB);

    /* 角速度：先算 rad/s，再转 deg/s */
    float w_rad = R * 0.25f / rot_den * (FL_AngleVelFB - FR_AngleVelFB + RL_AngleVelFB - RR_AngleVelFB);
    Robot_AngleVel = w_rad * 180.0f / PI;   // deg/s
}
