# Hardware and wiring

TrackBalance uses an STM32F103C8T6 controller, BMI320 IMU, DRV8833 motor driver, dual quadrature encoders, five underside TCRT5000 sensors and VG6328A Bluetooth Classic SPP. Board schematics belong to the course hardware designer. Use the actual board revision and wiring when reproducing the setup.

| Interface | Firmware connection |
|---|---|
| Motor PWM | TIM1, PA8–PA11 |
| Encoders | TIM2 and TIM3 |
| IMU | I²C1 remapped to PB8/PB9 |
| Optical sensors | PB11–PB15, digital |
| Bluetooth | USART1 remapped to PB6/PB7, 115200 baud |

Before enabling balance on another chassis, verify each wheel channel and direction with wheels clear of the floor, encoder sign in the forward direction, and pitch and yaw orientation. The firmware uses positive forward encoder velocity. The current board-specific motor and encoder polarity lives in [app_config.h](../firmware/App/config/app_config.h). Keep motor power disconnected during programming and reset.


## 正式板接口

| 子系统 | 当前固件配置 |
| --- | --- |
| 主控与时钟 | STM32F103C8T6，64 KiB Flash、20 KiB RAM。HSE 8 MHz 经 PLL 到 72 MHz，已写入 `BalanceCar.ioc`。 |
| 电机右／左 | CN1 右轮用 PA8/PA9、TIM1 CH1/CH2。CN2 左轮用 PA10/PA11、TIM1 CH3/CH4。TIM1 由 `motor.c` 初始化为 20 kHz。 |
| 编码器右／左 | 右轮 TIM2 在 PA0/PA1，左轮 TIM3 在 PA6/PA7。使用 TI12 四倍频。 |
| 光电 | 五路 TCRT5000 经 74HC14，输入 PB11～PB15。 |
| IMU | BMI320，I²C1 重映射到 PB8/PB9。 |
| 蓝牙 | VG6328A 经典蓝牙 SPP，USART1 重映射到 PB6/PB7，115200 8N1。 |
| 指示灯 | PC13，低电平点亮。 |
