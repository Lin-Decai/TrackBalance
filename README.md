# BalanceCar 光电管平衡车

2026 智能汽车竞赛校内选拔项目。主控 STM32F103C8T6，DRV8833 驱动两路 N20 电机，五路 TCRT5000 循迹，蓝牙串口在线调参。开发顺序是先站稳，再走直线，最后循迹。控制分三环：角度 100Hz，速度 20Hz，转向 20Hz。

## 硬件

| 项目 | 配置 |
|---|---|
| 主控 | STM32F103C8T6，64KB Flash / 20KB RAM |
| 时钟 | HSE 8MHz × 9 = 72MHz，APB1 36MHz，APB2 72MHz |
| 电机驱动 | DRV8833 双 H 桥，无电流采样，nFAULT 未接 MCU |
| 电机 | N20 减速电机 ×2，AB 相霍尔编码器，7 ppr，4 倍频后电机轴一圈 28 计数 |
| IMU | BMI320，I2C1 100kHz，7 位地址 0x68（SDO 高时为 0x69） |
| 蓝牙 | VG6328A，经典蓝牙 SPP，USART1 115200 8N1 |
| 光电 | TCRT5000 ×5 + 74HC14，PB11~PB15 数字输入 |
| 电源 | 电池 7.7~8.1V，TPS563201 转 5V，AMS1117 转 3.3V |

引脚：

| 功能 | 引脚 | 说明 |
|---|---|---|
| 电机 PWM | PA8 / PA9 / PA10 / PA11 | TIM1 CH1~CH4，20kHz（ARR=3599） |
| 编码器左 / 右 | PA0 / PA1，PA6 / PA7 | TIM2 / TIM3 编码器模式 TI12 |
| 五路光电 | PB11~PB15 | 连续 5 位，一次 `GPIOB->IDR` 读完 |
| IMU | PB8 / PB9 | I2C1 重映射 |
| 蓝牙 | PB6 / PB7 | USART1 重映射 |
| LED | PC13 | 低电平点亮，弱驱动，软件 PWM |

几个硬件上的坑：

- DRV8833 输入脚没有下拉，MCU 复位时引脚悬空，电机会乱转。烧录和上电前先断电机电源，硬件上要加 10kΩ 下拉。
- PC13 只能弱驱动、限速 2MHz，用不了硬件 PWM，LED 用 DWT 周期计数器做软件 PWM。
- 光电板是旋转 180° 装的，`photoelectric.c` 里用 `PHOTO_POS_INVERT` 把位图翻回物理左右。
- `BalanceCar.ioc` 里的时钟还是 8MHz，`main.c` 里手改成 HSE×9；TIM1 也在 `motor.c` 里初始化，没有写进 `.ioc`。重新生成 CubeMX 代码时留意时钟配置。

## 控制结构

| 环节 | 频率 | 输入 | 输出 |
|---|---|---|---|
| 循迹层 | 100Hz | 五路光电位图、陀螺 Z 轴角速度 | 目标速度、目标速差 |
| 速度环 | 20Hz | 左右轮平均速度 | 目标倾角 |
| 角度环 | 100Hz | 俯仰角 | 平均占空比 |
| 转向环 | 20Hz | 左右轮速差 | 差速占空比 |

左右轮占空比：

    左 = 平均 - 差速 / 2
    右 = 平均 + 差速 / 2

五路光电每 2ms 采样一次，做 3 帧多数表决；位置按加权质心算，范围 -100 到 +100。中心死区 10，|pos| 超过 30 和 60 时速度分别降到 85% 和 70%。

全白先看上一次有效位图：内侧探头压过线，先按探头间隙处理，最多容忍 600ms；超过 600ms，或上次压线的是外侧探头，就按丢线累计。累计 250ms 后开始搜索，1.5s 还没找回就停止转向，按 0.4 倍基础速度直行。

循迹层的转向量只是目标速差，不直接叠加占空比，由转向环闭环执行。差速限幅放到 1.4 倍目标速度，内轮还剩 0.3 倍速度，不会反转。

实现要点：

- PID 都按固定周期计算，不按 dt 归一化；微分作用在测量值上，目标突变不会打微分项。
- 速度环比角度环慢 5 倍。两环同频会互相打架，加一点速度环就高频抖。
- 角度环输出叠了 43 个百分点的静摩擦补偿。本车起转门槛约 55%，不加补偿，小误差推不动轮子。
- 速度环取 5 个控制周期的平均速度，相当于 50ms 窗口，比单拍读数稳。

## 参数

三环增益、IMU 零点和保护角在 `App/param.c`，循迹参数在 `App/line_track.c`。`SET KEY VALUE` 立即生效，掉电丢失；`LINE P` 打印全部循迹参数。

常用默认值：`A_KP` 3.0、`A_KD` 9.0、`A_OFFSET` 43；`S_KP` 0.6、`S_KI` 0.015；`TURN` 2.0、`T_KI` 0.3；`L_KP` 0.08、`L_KD` 0.5、`L_KDYAW` 0.06、`L_BASE` 8。

`SET` 还支持 `FALL`、`PZERO`、`PSIGN`、`PAXIS` 和所有 `L_` 开头的参数。非循迹时的速度目标用 `SET TSPEED n`。

## 命令

USART1，115200 8N1，命令以 `\r\n` 结尾，ASCII。上电先 `GET` 看 IMU 是否就绪，扶正后 `ENABLE` 进入平衡，`START` 开始循迹。

| 命令 | 作用 |
|---|---|
| `GET` | 打印全部状态，多行 |
| `STATUS` | 单行状态，给上位机轮询 |
| `PID` | 三环目标 / 实际值和时间戳 |
| `ENABLE` / `E` | 进入平衡 |
| `DISABLE` / `D` | 退出平衡，电机停 |
| `START` / `STOP` | 开始 / 停止循迹，带斜坡；STOP 后继续直立 |
| `LINE ON` / `LINE OFF` | 单独开关循迹 |
| `LINE RESET` | 复位循迹滤波器并重新软起步 |
| `LINE` | 打印循迹实时状态 |
| `LINE P` | 打印循迹参数 |
| `SET KEY VALUE` | 改参数 |
| `ZERO` | 把当前俯仰角设为零点 |
| `CALGYRO` | 标定陀螺零偏，静止、未使能，约 1s |
| `RECOVER` | 重新初始化 IMU 和 I2C |
| `GO ms` | 平衡中按测试速度（默认 10 counts/10ms）跑指定毫秒，到时恢复原目标 |
| `TURN bias ms` | 平衡中按给定目标速差跑指定毫秒 |
| `MOTOR=L/R/B:duty[:ms]` | 电机测试，先退出平衡和循迹，到点自动停 |
| `ESTOP` | 立即断输出，车会倒 |

`LOG ON` 后每 50ms 输出一行 CSV，`LOG OFF` 关闭：

    L,pos_raw,pos,steer,speed,A,SL,SR,TUR

依次是原始位置、滤波位置、目标速差、目标速度、压线路数、左右轮速、转向环输出。

## 上电与保护

`APP_AUTO_START` 默认 0，上电不驱动电机，正常跑车要发 `ENABLE` 或 `START`。

倒地保护角默认 64°。IMU 连续 100ms 无数据、单侧输出 ≥85% 且轮速 ≤3 counts/10ms 持续 800ms，都会退出平衡、停电机、退出循迹。保护后要手动重新使能。

| 状态 | LED |
|---|---|
| 待机 / DISABLE | 呼吸，2s 一个周期 |
| 平衡中 | 慢闪 1Hz |
| 循迹中 | 常亮 |
| STOP 斜坡中 | 快闪 5Hz |
| 保护停机 | 三短一长 |

## 上位机

`tools/BalanceCarControl.exe` 通过蓝牙连 VG6328A，可以开关平衡和循迹、看状态、画三环曲线。源码 `BalanceCarControl.cs` 在同目录。

取状态时轮询两条命令：`STATUS` 拿单行状态，`PID` 拿三环目标 / 实际值和时间戳。`STATUS` 里带 `ER`、`PP`、`PD`、`PY`、`GZ`、`GP`、`LM`、`TUR`、`CFG`，用来拆解转向输出、核对当前参数。控制按钮发的是 `ENABLE`、`START`、`STOP`、`DISABLE` 和 `SET`。回执字段见 `comm.c`。未使能平衡时 `PID` 的 `V=0`，上位机会提示没有 PID 数据。

## 构建与烧录

需要 CMake 3.22 以上、Ninja、arm-none-eabi-gcc，烧录另需 OpenOCD。`cmake/gcc-arm-none-eabi.cmake` 按 `arm-none-eabi-` 前缀找编译器，工具链的 `bin` 要加进 PATH。

    cmake --preset Debug
    cmake --build --preset Debug

产物在 `build/Debug/`，包括 `.elf`、`.hex`、`.bin`。`Release` 预设用 `-Os`。`Drivers/CMSIS` 里的 DSP、Lib、NN 等未用组件没有进仓库，不影响编译。

烧录用 ST-Link，接 SWDIO、SWCLK、GND、3V3。烧录前断开电机电源。

    openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "adapter speed 1000" -c "program build/Debug/BalanceCar.elf verify reset exit"

看到 `Verified OK` 表示写入并校验通过。

主机侧测试不需要硬件，用主机 gcc：

    powershell -ExecutionPolicy Bypass -File tests/run_host_tests.ps1

脚本用 gcc 编译 5 个控制模块，跑 5 组测试，覆盖静摩擦补偿、限幅和测量值微分、电机方向与转向反馈、五路光电全部位图与循迹丢线 / 起停斜坡、位置微分、PID 遥测。当前全部通过。

## 现状

截至 2026-11-21：

- 电源、电机正反转、编码器、五路光电、蓝牙、IMU 的基本功能都实测过。
- 角度环能站住，还有前后漂移和偶发高频抖，没长时间稳定。
- 速度环已闭环，未整定。
- 循迹能跟线；回正还偏软，2026-11-21 调了间隙容忍、`L_KD` 和差速限幅，效果待实车验证。转向积分在目标速差回 0 时清零。
- 参数只放在 RAM，掉电恢复默认值。

下一步先验证这轮回正改动，再细调 `L_KDYAW`、`L_KD`。之后把基础速度从 8 提到 10~12，做参数 Flash 保存，最后把 `.ioc` 时钟同步到 72MHz。

## 目录

    App/             手写代码（12 个模块）
    Core/            CubeMX 生成的 main / gpio / i2c / tim / usart / it
    Drivers/         STM32F1 HAL 和 CMSIS
    cmake/           工具链文件和 CubeMX 源文件清单
    tests/           主机侧单元测试
    tools/           蓝牙调参上位机（C# 源码和预编译 exe）

## 其他

- `Drivers/` 是 ST 和 ARM 的官方文件，遵循各自许可，不改。`Core/` 只动 USER CODE 区域，手写代码都放 `App/`。
- 控制结构参考江协科技平衡车教程和 TAOtao-66-hub/stm32-pd-line-follower，循迹速差闭环参考掘金《让小车沿线转得顺：循迹位置环 PID》，代码按本车硬件和符号重写。
- `tools/BalanceCarControl` 和固件里的 `STATUS`、`PID` 接口由同学提供，2026-11-21 合入。
