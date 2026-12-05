[English](README.md)

# TrackBalance

**基于 STM32F103 的两轮光电平衡小车，使用五路光电传感器（TCRT5000）进行红外循迹，结合编码器与 IMU 航位推算、Pure Pursuit 路径跟踪、三环 PID 和网页蓝牙调参。**

[![主控](https://img.shields.io/badge/MCU-STM32F103-155EEF)](#硬件)
[![控制](https://img.shields.io/badge/Control-Cascaded%20PID-6D28D9)](#代码)
[![调参](https://img.shields.io/badge/Tuning-Bluetooth%20SPP-007A5E)](#蓝牙控制台)
[![校内考核](https://img.shields.io/badge/Campus%20trial-196.4%20s-9A4D00)](#考核成绩)

<img src="docs/images/competition-car.jpg" alt="TrackBalance 考核实际用车" width="600">

## 考核成绩

**196.4 s · 第二次校内考核 · MODE 2 混合循迹**

[考核记录与遥测节选](records/20261205_campus_trial_mode2/README.md)

小车从 M34 发车，计时器放在 M01 到 M02 之间靠近 M01 的位置。第一次经过计时器开始计时，第二次经过结束计时。固件日志中约 202.5 s 则是从首次上报运行到固件在发车段附近判定圈末的间隔，两组时间的起止位置不同。

## 硬件

| 器件 | 用途 |
|---|---|
| STM32F103C8T6 | 控制调度和循迹计算 |
| BMI320 和双轮编码器 | 估计姿态、航向和行驶距离 |
| 五路 TCRT5000 | 读取车底的赛道黑线 |
| DRV8833 和两台减速电机 | 驱动左右轮 |
| VG6328A | 通过经典蓝牙 SPP 连接调参控制台 |

## 代码

角度环维持直立，速度环用目标倾角调节前进速度，转向环通过左右轮差动控制方向。**MODE 2** 沿预建地图估计当前位置，用 Pure Pursuit 计算转向，并在允许的路段用光电信息纠正偏差。

| 目录 | 职责 |
|---|---|
| [App/control](firmware/App/control/) | 姿态融合、PID 和平衡控制 |
| [App/tracking](firmware/App/tracking/) | 纯光电、地图混合和分段循迹 |
| [App/communication](firmware/App/communication/) | 串口命令、参数回读和遥测 |
| [tools/track](tools/track/) | 赛道几何与固件路径表生成 |

参阅 [系统架构](docs/architecture.md)、[MODE 2 混合循迹](docs/modes/mode2-hybrid.md) 和 [构建上手](docs/getting-started.md)。

## 蓝牙控制台

网页控制台可以点选地图起跑位姿、观察实时曲线、读写固件参数并保存日志。连接、调参和日志格式见 [蓝牙控制台手册](tools/BluetoothConsole/README.md)。

**MODE 2 赛道地图**

<img src="docs/images/mode2-track.png" alt="MODE 2 赛道地图与起跑位姿操作区" width="600">

**MODE 2 参数页**

<img src="docs/images/mode2-tuning.png" alt="车辆尚未连接时的 MODE 2 参数页" width="600">

## 快速上手

1. 安装 Arm GNU Toolchain、CMake、Ninja 和 OpenOCD。
2. 在仓库根目录构建 Release 固件：

   ```sh
   cd firmware
   cmake --preset Release
   cmake --build --preset Release
   ```
3. 断开电机动力，保持主板供电并连接 ST-Link。按 [构建与烧录指南](docs/getting-started.md) 烧录并校验 `firmware/build/Release/BalanceCar.elf`。
4. 打开 [蓝牙控制台](tools/BluetoothConsole/README.md)，连接车辆，选 MODE 2，在地图上设置与实车一致的起跑位姿，再发 `START`。
