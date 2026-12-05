# TrackBalance

**STM32 self-balancing line follower with five TCRT5000 infrared reflectance sensors, encoder and IMU odometry, Pure Pursuit path tracking, cascaded PID control, and a Bluetooth tuning dashboard.**

TrackBalance 是一台基于 STM32F103 的光电平衡小车，使用五路光电传感器，支持红外循迹、预建图混合循迹和网页蓝牙调参。[简体中文文档](README.zh-CN.md)

[![MCU: STM32F103](https://img.shields.io/badge/MCU-STM32F103-155EEF)](#hardware)
[![Control: Cascaded PID](https://img.shields.io/badge/Control-Cascaded%20PID-6D28D9)](#firmware)
[![Tuning: Bluetooth SPP](https://img.shields.io/badge/Tuning-Bluetooth%20SPP-007A5E)](#bluetooth-console)
[![Campus trial: 196.4 s](https://img.shields.io/badge/Campus%20trial-196.4%20s-9A4D00)](#competition-result)

<img src="docs/images/competition-car.jpg" alt="TrackBalance competition vehicle" width="600">

## Competition result

**196.4 s · Second campus qualification trial · MODE 2**

[Run record and telemetry excerpt](records/20261205_campus_trial_mode2/README.md)

The car launched at M34. The timing gate was between M01 and M02, near M01. The first crossing started the timer and the second ended the timed lap. The firmware recorded about 202.5 s from its first running sample to its own lap detection near the launch position. These measurements use different reference points.

## Hardware

| Component | Function |
|---|---|
| STM32F103C8T6 | Runs the control loops and tracking logic |
| BMI320 IMU and two wheel encoders | Estimate pitch, yaw and travelled distance |
| Five TCRT5000 sensors | Read the track line under the chassis |
| DRV8833 and two geared motors | Drive the two wheels |
| VG6328A | Bluetooth Classic SPP link to the console |

## Firmware

The pitch loop keeps the vehicle upright. The speed loop adjusts the target pitch, and the steering loop applies differential motor output. In **MODE 2**, the firmware projects encoder and IMU odometry onto a predefined course, uses Pure Pursuit for steering and applies optical corrections where the route permits them.

| Source | Role |
|---|---|
| [App/control](firmware/App/control/) | Attitude estimation, PID and balance control |
| [App/tracking](firmware/App/tracking/) | Optical tracking, map tracking and segmented mode |
| [App/communication](firmware/App/communication/) | Serial commands, parameter readback and telemetry |
| [tools/track](tools/track/) | Course geometry and firmware path generation |

See the [architecture guide](docs/architecture.md), [MODE 2 guide](docs/modes/mode2-hybrid.md) for source layout, modes and build details.

## Bluetooth console

The browser console displays the course, live control signals and parameter readbacks. It also sends firmware commands and records telemetry for later analysis. See the [English console quick start](tools/BluetoothConsole/README.en.md) and [illustrated manual](tools/BluetoothConsole/README.md).

**MODE 2 course map**

<img src="docs/images/mode2-track.png" alt="MODE 2 course map and start position controls" width="600">

**MODE 2 tuning panel**

<img src="docs/images/mode2-tuning.png" alt="MODE 2 tuning panel before connecting a vehicle" width="600">

## Quick start

See the [build and first-run guide](docs/getting-started.md) for the complete setup.

1. Install Arm GNU Toolchain, CMake, Ninja and OpenOCD.
2. From the repository root, run:

   ```sh
   cd firmware
   cmake --preset Release
   cmake --build --preset Release
   ```
3. Disconnect motor power, keep the controller powered and connect ST-Link. Flash and verify `firmware/build/Release/BalanceCar.elf` using the [build and flashing guide](docs/getting-started.md).
4. Launch the [Bluetooth console](tools/BluetoothConsole/README.md), pair the vehicle, select MODE 2 and set the start pose on the map before sending `START`.
