# RM_Final_Project
The iHiter RM final project

## 工程入口

| 内容 | 位置 |
| --- | --- |
| STM32F407VET6 固件 | [Keil 工程](firmware/cubemx/MDK-ARM/C1_F407.uvprojx) · [CubeMX 配置](firmware/cubemx/C1_F407.ioc) |
| 接线、编码器与运动标定 | [板级说明](firmware/C1_Bench/README.md) · [参数与使能开关](firmware/cubemx/Core/Inc/c1_settings.h) |
| C1 平板遥控台 | [源码与使用说明](android/README.md) · [APK](android/downloads/c1-tablet-debug.apk) |
| RM 小车控制 1.0（独立安装包） | [RMController-1.0.apk](RMController-1.0.apk)；与本固件的通信兼容性待实测 |
| 默认关闭运动输出的联调固件 | [HEX](firmware/downloads/C1_F407-no-motion.hex) |

## STM32 主循环

[main.c](firmware/cubemx/Core/Src/main.c) 初始化外设和音频，再由以下入口运行各组模块。默认 HEX 的底盘和机械臂运动输出关闭，启用条件见板级说明。

| 运行入口 | 实际调用 |
| --- | --- |
| USART1 收到字节 | 串口中断 → `App_PollBluetooth` → `RemoteFrame_Byte`，解析运动或音频帧 |
| SysTick，每 10 ms 执行控制 | `App_Loop` → 手动调用 `Arm_Tick`、`Robot_To_Wheel`，自动循迹调用 `autoControl` → `calculate`（PID）及 `Robot_To_Wheel` → `Motor_ApplyWheelTargets` |
| 前台循环 | 按平板的播放或暂停请求调用 `StartPlay` 或 `EndPlay`，由 `Audio_Service` 从 SD 卡补充 I²S 音频数据 |

- `Remote_Read()` 提供有效且未超时的遥控指令。
- `Motor_Stop()` 停止底盘并清除旧轮速目标。
- `Motor_ApplyWheelTargets()` 将四轮角速度目标交给电机控制。
- 手动和循迹共用 `wheel.h` 中的 `Robot_To_Wheel()`。先按实车填写 `Wheel_Data` 的轴距、轮距、轮半径（mm）和装轮符号（±1）。
- 蓝牙接收层在 USART1 中断中将完整解码的命令交给 `Remote_Submit(&cmd, received_ms)`。接收时间与主循环均使用 `HAL_GetTick()`。遥控端须周期性更新有效指令，松手发送 STOP，重连时清理排队的旧指令。超时参数应大于正常发送间隔并经断联实测。
- 启用循迹前调用 `OrientConfigure(forward_mm_s, turn_deg_s, lateral_gain_mm_s, yaw_gain_deg_s)`。前两项是前进速度和转弯速度，后两项是每单位传感器偏差对应的横向和角速度比例增益。默认输出为零，增益符号、速度和黑线电平应在台架确认。前排全部失线时，即使后排仍有普通循迹信号，也会在当次控制周期停车并锁存 `LOSE`。已进入终点线且后排同时确认终点时锁存 `END`。两种状态都要先退出 AUTO 再重新启动。

## L298N 电机与 PWM 舵机驱动

[C1 开发板接线与 CubeMX 配置](firmware/C1_Bench/README.md)列出四轮 L298N、电机编码器、四舵机、两块循迹、HC-05 和 SDIO/I²S2 的排针与定时器分配。

将 `actuators.c` 加到 Keil 工程，并把 `actuators.h` 所在目录加入头文件搜索路径。在 CubeMX 中配置好 GPIO 和定时器，完成 MX 初始化后再启动各通道。每个电机和舵机各建一份配置，电机按照 FL、FR、RL、RR 对应到实车轮位。

- **电机**：L298N 的每路 EN 接一个定时器高有效 PWM 通道，IN1/IN2 接推挽输出 GPIO，初始均为低。若驱动板用 EN 跳帽将 EN 固定为高，接 PWM 前拔掉对应跳帽。按 FL、FR、RL、RR 填写四份 `DriveMotorConfig`，含每轮实测满占空比角速度 `max_rad_s`，用 `Motor_Init(config)` 统一启动，返回 HAL_OK 后才进入运行。用 `MotorDriver_SetDuty()` 给出 −1000 至 +1000 的有符号占空比，0 关闭 EN，使轮子滑行停止。初次调试架空逐轮点动，按实测调整各轮方向。正常控制通过 `Motor_ApplyWheelTargets()` 换向。它先关闭该轮 EN，再根据编码器静止采样或实测滑停时间放行反转；直接调用底层 `MotorDriver_SetDuty()` 时，调用方负责确认轮子已经停稳。
- **舵机**：每路使用独立的高有效 PWM 通道。定时器计数频率设为 1 MHz，ARR 设为 19999。按实测为每个关节填写 `min_us`、`max_us` 和安全的初始脉宽，其中最小值应小于最大值。调用 `ServoDriver_Start()` 并检查返回值，运行时用 `ServoDriver_SetPulse()` 设置微秒脉宽，输出会限制在该关节的范围内。电机和舵机 PWM 如需不同频率，应分配到不同定时器。
- **主循环接入**：`drive.c` 的 `Motor_Stop()` 置零四轮输出和目标。`Motor_ApplyWheelTargets()` 按标定轮速换算占空比，启用编码器反馈时再按实测轮速修正，任一轮超限时四轮等比例缩放。遥控失联时由主循环调用停车接口。

## C1 机械臂手动遥控

C1 设计有两个 roll 轴、一套齿轮齿条升降和一个夹爪。飞书说明给出的升降行程是 30 mm。程序按近底盘 roll、近夹爪 roll、升降、夹爪四个逻辑通道控制，每次手动点动一个关节，同时可以驾驶底盘。取物时先闭爪、抬离限位，再后退；运输时保持夹爪的最后目标位置。

1. 在 CubeMX 中配置四路舵机 PWM 和一个蓝牙 UART（8N1，波特率与模块一致）。将 `arm.c`、`remote_frame.c` 连同原有驱动加入工程。用 `ArmJoint joints[ARM_JOINT_COUNT]` 填写各通道的定时器、通道、两端安全脉宽、上电初始脉宽和 `positive_step_us`。最后一项表示每个 10 ms 周期的脉宽增量，符号决定正转、上升或闭爪的方向。四组数据均需在实际机构上标定。
2. 在定时器初始化后调用 `Arm_Init(joints)`，检查返回值为 `HAL_OK`。该函数会启动全部舵机并输出初始脉宽。遥控由 `App_Init(remote_timeout_ms)` 初始化。固件在 USART1 接收中断中取字节，SysTick 驱动 10 ms 控制周期；串口溢出会丢弃损坏的一行并撤销旧的运动指令。
3. 手机蓝牙串口端发送 ASCII 文本，每帧以换行结束。手动帧格式为 `M,vx,vy,yaw,key`，前两项是 mm/s，第三项是 deg/s。四项同时更新，单独动臂时三个速度都填 0。按住时周期重发，重发间隔须小于配置的超时。松键发送保持帧。

| key | 机械臂动作 |
| --- | --- |
| 1 / 2 | 近底盘 roll 正转 / 反转 |
| 3 / 4 | 近夹爪 roll 正转 / 反转 |
| 5 / 6 | 升 / 降 |
| 7 / 8 | 闭爪 / 开爪 |
| - | 各舵机保持最后目标 |

例如发送 `M,0,0,0,7` 闭爪，松键发送 `M,0,0,0,-`。发送 `M,0,0,0,5` 抬升，再发保持帧。`S` 是停车并保持臂姿，`A` 是半自动循迹并保持臂姿。失联超时后底盘停车，四路 PWM 保持最后目标，避免程序主动松爪。重新上电会再次输出标定的初始位置。实体急停和断电后的负载保持能力需单独验收。
