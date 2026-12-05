# C1 chassis bench glue

`c1_bench_glue.c` connects the shared application template to the CubeMX
handles and motor direction macros. It does not initialize peripherals and is
not called automatically. The normal startup remains stopped until a caller
explicitly supplies measured geometry, four signed encoder counts per wheel
turn, and a nonzero remote timeout to `C1_Bench_Init()`.

Call order in the CubeMX `main()` is:

1. `HAL_Init()` and the HSI `SystemClock_Config()`.
2. Initialize the configured peripherals. The motor glue needs
   `MX_GPIO_Init()`, `MX_TIM5_Init()`, `MX_TIM9_Init()`, and
   `MX_USART1_UART_Init()`.
3. Call `C1_Bench_Init(&config)` only for an explicitly enabled bench build.
4. Enable the USART1 receive interrupt and SysTick control loop. The foreground
   reads the SD card while the interrupts continue to service the remote and motors.

`C1_BenchConfig.geometry` must contain nonzero wheelbase, track, and radius in
millimetres, with `Sign` set to `+1` or `-1`. For `Sign = +1`, equal
wheelbase and track make the yaw term zero and initialization fails. If the
measurements match, verify the physical roller orientation before enabling drive.
Wheel order is FL, FR, RL, RR. Direction
polarity is set by each wheel's IN1/IN2 wiring and must be checked with the
chassis raised before floor operation.

## L298N 接线

| 轮位 | 驱动板通道 | EN（PWM） | 第一方向脚 | 第二方向脚 | 编码器 A / B |
| --- | --- | --- | --- | --- | --- |
| FL 左前 | 板 1 A | PA0（J2-23），TIM5_CH1 | PC0（J2-17） | PC1（J2-18） | PA5（J2-28）/ PA1（J2-24），TIM2 |
| FR 右前 | 板 1 B | PE5（J2-14），TIM9_CH1 | PC2（J2-19） | PD3（J3-23） | PC6（J3-39）/ PC7（J3-38），TIM3 |
| RL 左后 | 板 2 A | PA2（J2-25），TIM5_CH3 | PC4（J2-31） | PC5（J2-32） | PD12（J3-43）/ PD13（J3-42），TIM4 |
| RR 右后 | 板 2 B | PA3（J2-26），TIM5_CH4 | PD5（J3-21） | PD6（J3-20） | PE9（J2-37）/ PE11（J2-39），TIM1 |

A 路方向脚为 IN1/IN2，B 路方向脚为 IN3/IN4。拔掉驱动板 ENA/ENB 跳帽后接 PWM。
编码器 A/B 直接接 STM32，供电电压和信号电平按实际编码器核对。
MC520P30 标称堵转 3 A，高于 L298 每桥 2 A 的直流绝对最大额定值，台架点动应限流。
[ST L298 数据手册](https://www.st.com/resource/en/datasheet/l298.pdf)

## CubeMX 时钟与定时器

工程配置见 [C1_F407.ioc](../cubemx/C1_F407.ioc)，使用 STM32CubeMX 6.18.1、STM32Cube FW F4 V1.28.3，并生成 MDK-ARM V5 工程。固件以 16 MHz HSI 驱动主 PLL，SYSCLK/HCLK 为 168 MHz，APB1/APB2 分别为 42/84 MHz，对应定时器时钟为 84/168 MHz。主 PLL 的 48 MHz 输出用于 SDIO。

| 用途 | 定时器 | PSC | ARR | 输出 |
| --- | --- | ---: | ---: | --- |
| 电机 PWM | TIM5 | 0 | 4199 | 20 kHz |
| 电机 PWM | TIM9 | 0 | 8399 | 20 kHz |
| 舵机 | TIM10、TIM11 | 167 | 19999 | 1 µs 计数，50 Hz |
| 舵机 | TIM12 | 83 | 19999 | 1 µs 计数，50 Hz |
四个编码器定时器在启动时开始正交计数。在 Keil 中观察四路 CNT，逐轮沿正驱动方向转动输出轮一圈，将有符号的计数变化按 FL、FR、RL、RR 填入 `counts_per_turn`（包含四倍频和减速比）。C1 按实测轮速误差运行 PI，直接输出 PWM。初值和 `pwm_limit_permille` 在 `c1_settings.h`，运行中可在 Keil Watch 修改 `c1_wheel_kp` 和 `c1_wheel_ki`。`Ki = 0` 时只用 P。单次采样的计数变化须小于定时器量程的一半，控制间隔超过 20 ms 会停车并重新采样。

起步时 PWM 可在 150 ms 内逐渐提高到 `pwm_limit_permille`，收到编码器计数变化后回到 PI 控制。连续驱动 300 ms 没有计数变化时，四轮一起停车并锁定，检查编码器和电机后重新上电。调低目标轮速会立即撤销起步补偿。

换向时先关四路 EN，再同时检查需要反转的轮子是否有三次静止采样且已经过 `reversal_delay_ms`。按四轮顺序填写预期负载和最高测试速度下的实测滑停时间。任一路填 `0` 时，要求该轮反转的整车指令会保持停车，仍可恢复原方向。故障处理入口会关闭定时器 PWM 并拉低四路 EN。

## 舵机、循迹、蓝牙和音频

| 外设 | STM32 接线 |
| --- | --- |
| 底座舵机 | PB8（J3-14），TIM10_CH1 |
| 手腕舵机 | PB9（J3-13），TIM11_CH1 |
| 升降舵机 | PB14（J2-48），TIM12_CH1 |
| 夹爪舵机 | PB15（J3-48），TIM12_CH2 |
| 前排循迹 OUT1–8 | PE0、PE7、PE8、PE10、PE12、PE13、PE14、PE15（J3-12、J2-35、J2-36、J2-38、J2-40、J2-41、J2-42、J2-43） |
| 后排循迹 OUT1–8 | PD0、PD1、PB6、PD7、PD8、PD9、PD10、PD11（J3-26、J3-25、J3-16、J3-19、J3-47、J3-46、J3-45、J3-44） |
| HC-05 | RXD 接 PA9，TXD 接 PA10，USART1 9600 8N1。PE2（J2-11）预留为输入，按模块额外脚的用途确认方向。 |
| 板载 TF 卡 | SDIO D0–D3 为 PC8–PC11，CLK 为 PC12，CMD 为 PD2。 |
| I²S2 功放 | BCLK 接 PB13（J2-47），WS 接 PB12（J2-46），DIN 接 PC3（J2-20）。三线输出，MCLK 禁用。 |

舵机脉宽、底盘速度和几何参数在实车标定后填入
`firmware/cubemx/Core/Inc/c1_settings.h`，再启用对应子系统。轴距、轮距、轮半径和四轮每转计数按实车核对。舵机需逐关节确认安全脉宽、初始位置和点动步长。循迹速度和增益需在确认黑线电平及纠偏方向后标定。发布 HEX 保持三个运动使能为 0。

FatFs 在尝试挂载时初始化卡并切换到 SDIO 4 位模式。PE6 是唯一的 SD_DETECT，配置为低电平有效的 GPIO 输入并启用内部下拉。板载卡座没有独立卡检测信号时，将 PE6 接到 GND 固定为低电平，固件始终尝试挂载，由挂载结果确认卡是否可读。
I²S2 配置为 44.1 kHz、16 位主机发送，CubeMX 显示实际采样频率约 44.108 kHz。发送 DMA 为 DMA1 Stream4 Channel0 环形模式。
SD 块读写和随后等待卡就绪使用 1000 ms 超时。重新生成 CubeMX 的 FatFs 驱动后，可用 `python tests/run_sd_write.py` 核对写入超时路径。
将 44.1 kHz、16 位、立体声 PCM WAV（标准 44 字节头）命名为 `a.wav`，放在 FAT 格式卡的根目录，上电前插卡。操作手在 C1 平板点击播放（`P`）或暂停（`Q`）。播放时循环读取音频，串口和 10 ms 控制周期独立于前台读卡。读卡或 I²S DMA 出错后停止播放，再点一次播放会重新打开文件并从头播放。正常暂停后继续播放会保留进度。
