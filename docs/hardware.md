# Hardware and wiring

TrackBalance uses an STM32F103C8T6 controller, BMI320 IMU, DRV8833 motor driver, dual quadrature encoders, five underside TCRT5000 sensors and VG6328A Bluetooth Classic SPP. Board schematics belong to the course hardware designer. Use the actual board revision and wiring when reproducing the setup.

| Interface | Firmware connection |
|---|---|
| Motor PWM | TIM1, PA8–PA11 |
| Encoders | TIM2 and TIM3 |
| IMU | I²C1 remapped to PB8/PB9 |
| Optical sensors | PB11–PB15, digital |
| Bluetooth | USART1 remapped to PB6/PB7, 115200 baud |

Before enabling balance on another chassis, verify each wheel channel and direction with wheels clear of the floor, encoder sign in the forward direction, and pitch and yaw orientation. The firmware uses positive forward encoder velocity. The current board-specific motor and encoder polarity lives in [app_config.h](../App/config/app_config.h). Keep motor power disconnected during programming and reset.
