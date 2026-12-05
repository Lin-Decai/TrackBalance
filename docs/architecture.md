# Architecture

`App/app_main.c` schedules sensing, navigation and motor control. Drivers convert raw sensor inputs into wheel increments, IMU measurements and five-bit optical masks. The attitude estimator supplies pitch. The tracking layer supplies a target average speed and wheel-speed difference. The balance controller uses speed, pitch and steering feedback to produce motor outputs.

| Layer | Location |
|---|---|
| Board configuration | [App/config](../firmware/App/config/) |
| Drivers and sensor input | [App/drivers](../firmware/App/drivers/) |
| Attitude, PID, balance | [App/control](../firmware/App/control/) |
| Optical, map and segmented tracking | [App/tracking](../firmware/App/tracking/) |
| Commands and parameter persistence | [communication](../firmware/App/communication/), [storage](../firmware/App/storage/) |

The nominal control tick is 10 ms. The speed controller runs at a lower rate. The latest parameter values come from the firmware; the web UI configures the vehicle and collects telemetry. See the [serial protocol](protocol.md) and [hardware interface notes](hardware.md).


### App 模块分工

| 文件 | 职责 |
| --- | --- |
| `app_main.c/.h`、`config/app_config.h` | 应用初始化、周期调度、循迹目标仲裁、停机保护及板级配置。 |
| `drivers/imu_bmi320.c/.h`、`control/attitude.c/.h` | IMU 驱动处理原始数据、标定和 I²C 恢复；姿态模块融合加速度与陀螺数据。 |
| `drivers/encoder.c/.h`、`drivers/photoelectric.c/.h` | 编码器处理计数回绕和轮向；光电驱动读取五路输入并输出位图与偏差。 |
| `control/pid.c/.h`、`control/balance.c/.h` | PID 提供限幅、积分和测量值微分；平衡模块组织控制环并合成两轮输出。 |
| `drivers/motor.c/.h`、`drivers/led.c/.h` | 电机 PWM 输出和 LED 状态显示。 |
| `tracking/line/line_track.c/.h` | MODE 0 光电规则与状态机，包括普通巡线、丢线、90°、120°、十字和环岛。 |
| `tracking/map/map_track.c/.h` | 位姿估计、路径跟踪、前视点、曲率、速度及差速，负责 MODE 1～3 的地图侧运行。 |
| `tracking/segmented/segmented_track.c/.h` | MODE 3 分段交接与低速光电状态机；头文件定义该模式的参数与默认值。 |
| `tracking/map/data/`、`tracking/segmented/data/` | 正式/调试赛道表、历史地图和 MODE 3 分段标记数据。 |
| `communication/`、`parameters/`、`storage/` | 蓝牙命令和遥测、运行参数默认值、Flash 参数持久化。 |
| `mode3_historical_map.h`、`segmented_track_data.h` | MODE 3 的历史混合地图数据和光电段几何数据。 |
| `param.c/.h`、`settings.c/.h` | 通用参数结构与初值，以及 Flash 读取、校验、保存和旧版本迁移。 |
| `comm.c/.h`、`telemetry_format.c/.h` | UART 中断收发、命令解析、参数读写和遥测编码。文本格式化有独立实现。 |

## 固件运行与接口单位

```mermaid
flowchart TD
    A["上电复位 → main → App_Init"] --> B["App_Poll"]
    B --> C["光电采样、蓝牙收发、参数保存检查"]
    B --> D["10 ms 控制拍"]
    D --> E["编码器、BMI320、姿态更新"]
    E --> F["循迹策略生成目标速度和目标轮速差"]
    F --> G["balance：角度环、速度环、转向环"]
    G --> H["保护检查 → motor → TIM1 PWM"]
```

- 角度环默认每 10 ms 执行，输出维持平衡所需的平均占空比。速度环和转向环默认每 5 拍执行，分别生成目标倾角和差速占空比。
- 平均速度是左右轮速度的均值，目标速差按左轮减右轮定义。速度和速差用编码器计数／10 ms。正目标速差对应右转，地图正偏航对应逆时针。
- 电机控制接口按负占空比前进约定，板级输出极性和编码器方向由 `app_config.h` 归一化。正向手推时，对应轮的 `ENC` 累计值应增大。
- `app_main.c` 决定本拍交给底盘的速度、转向和输出约束。各循迹模式共用 `balance.c` 和 `motor.c`。
- `APP_AUTO_START=0`。初始化时 PWM 输出为零。运行中检查 IMU、倾角和电机或编码器异常，保护停机时退出循迹并停电机。

## 循迹模式

| 模式 | 控制来源 |
| --- | --- |
| `MODE 0` 光电 | 按五路位图和状态机生成目标。弯道、十字与环岛可进入各自流程。 |
| `MODE 1` 地图 | 用里程和陀螺推算位姿，沿预建路径前视并生成目标。 |
| `MODE 2` 混合 | 地图提供路径，在配置允许的区段使用光电修正或搜索。 |
| `MODE 3` 分段 | 正式赛道上，M27→M28 中点至 M02 朝 M01 的四分之一点使用历史混合策略，其余路段使用低速光电和近原地转向。反向行驶时两个交接点的接管顺序互换。 |

## 维护入口

- 外设配置从 `BalanceCar.ioc` 入手，生成代码中的应用接入放在 USER CODE 区域。TIM1 的电机 PWM 由应用层管理。
- 添加 App 源文件时检查 `CMakeLists.txt`。修改可持久化结构时同时核对 `settings.c` 的版本和迁移。
- 修改命令或遥测字段时，核对固件解析、上位机适配器和已有日志用法。`tools/BluetoothConsole/adapters/mode3-parameters.mjs` 负责读取 MODE 3 头文件中的参数元数据。
- `tools/track/round_corners.py` 从赛道数据生成正式地图路径头文件。涉及 MODE 3 的地图或交接点时，同时检查其专用数据表和上位机地图表示。
- 硬件或赛道验收可沿 `records/` 中的日志和说明复核。源码具备某个模式与实车完成验证分别记录。
