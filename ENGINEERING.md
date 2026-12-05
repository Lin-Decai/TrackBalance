# BalanceCar 光电管平衡车

2026 智能汽车竞赛校内选拔项目。正式固件运行在 STM32F103C8T6 上，通过 BMI320 估计俯仰姿态、双轮编码器反馈速度、五路光电传感器检测赛道，使用 DRV8833 驱动两轮。Windows 上位机通过经典蓝牙串口读取状态、调节参数并记录日志。

## 如何审阅

| 查看目标 | 入口 |
| --- | --- |
| 上电初始化与主循环 | [Core/Src/main.c](Core/Src/main.c)、[App/app_main.c](App/app_main.c) |
| 姿态估计、三环控制与输出 | [姿态融合](App/control/attitude.c)、[平衡控制](App/control/balance.c)、[PID](App/control/pid.c)、[电机驱动](App/drivers/motor.c) |
| 五路光电、地图和分段策略 | [光电驱动](App/drivers/photoelectric.c)、[光电循迹](App/tracking/line/line_track.c)、[地图循迹](App/tracking/map/map_track.c)、[分段循迹](App/tracking/segmented/segmented_track.c) |
| 蓝牙指令、遥测与参数保存 | [蓝牙协议](App/communication/comm.c)、[遥测格式](App/communication/telemetry_format.c)、[Flash 参数保存](App/storage/settings.c) |
| 编译、验证与实车记录 | [CMakeLists.txt](CMakeLists.txt)、[tests/test_control.c](tests/test_control.c)、[实车记录](records/) |
| 操作与参数 | [底盘、光电和地图调参](docs/tuning/mode0-2.md)、[MODE 3 调参](docs/tuning/mode3.md)、[上位机说明](tools/BluetoothConsole/README.md) |

## 项目目录

```text
BalanceCar/
├── App/                     手写固件，按职责和循迹模式分层
│   ├── config/              板级极性、保护阈值和硬件配置
│   ├── control/              姿态融合、PID 与平衡控制
│   ├── drivers/              电机、编码器、IMU、光电和 LED 驱动
│   ├── communication/        蓝牙命令与遥测格式
│   ├── parameters/           运行参数及默认值
│   ├── storage/              Flash 参数持久化
│   └── tracking/             光电、地图和 MODE 3 分段循迹及其数据
├── Core/Src/                CubeMX 初始化、系统入口、MCU 中断与运行库支持
├── Core/Inc/                外设句柄声明、板级引脚和 HAL 配置
├── Drivers/
│   ├── STM32F1xx_HAL_Driver/ ST 的外设抽象层
│   └── CMSIS/               Cortex-M3 和 STM32F1 设备头文件
├── cmake/                   交叉编译器配置及 CubeMX 源文件清单
├── tests/                   主机断言、执行脚本和最小 HAL/GPIO 桩
├── tools/
│   ├── BluetoothConsole/    上位机页面、串口通信、适配器、绘图与日志
│   ├── track/               赛道源数据、参考图和路径生成工具
│   └── log_timeline.py      实车日志分析
├── records/                 随仓库保存的代表性实车记录
├── BalanceCar.ioc           CubeMX 外设和时钟配置
├── CMakeLists.txt           固件源文件、链接目标与镜像生成
├── CMakePresets.json        Debug 和 Release 构建入口
├── startup_stm32f103xb.s    复位入口及中断向量表
├── STM32F103XX_FLASH.ld     固件内存布局与参数页预留
├── docs/tuning/mode0-2.md          底盘和 MODE 0～2 参数手册
└── docs/tuning/mode3.md    分段循迹参数与实车操作手册
```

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

## 构建与验证

在本目录运行。需要 CMake 3.22 或更新版本、Ninja 和 Arm GNU Toolchain，工具可执行文件须在 PATH 中。

```powershell
cmake --preset Release
cmake --build --preset Release
```

`build/Release/` 生成 `.elf`、`.hex` 和 `.bin`。GCC 的 Release 使用 `-Oz -flto`，Debug 使用 `-O0 -g3`。烧录使用 Release，并以本次链接报告为准检查空间。链接脚本为程序分配 63 KiB Flash，末尾 1 KiB 留给设置页。

主机测试需要 PATH 中的本机 GCC，从工程根目录执行：

```powershell
powershell -ExecutionPolicy Bypass -File tests/run_host_tests.ps1
```

主机测试使用最小 HAL 桩验证控制计算、光电状态机、地图和分段逻辑及遥测格式。固件构建验证交叉编译与链接。烧录校验、传感器实测和赛道结果按对应记录分别确认。

2026-12-05 文档更新时，主机测试及独立目录中的 GCC 14.2.1 Release 构建通过。链接报告显示程序 Flash 占用 64,436／64,512 B，剩余 76 B。本次验证未烧录或运行实车。

烧录时断开电机动力、保持主板供电。接好 ST-Link 的 SWDIO、SWCLK、GND 和目标电压参考后执行：

```powershell
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "adapter speed 100" -c "program build/Release/BalanceCar.elf verify reset exit"
```

看到 `Verified OK` 表示写入内容已校验。DRV8833 输入在 MCU 复位期间可能悬空，因此烧录前需断开电机动力。

## 蓝牙与调参

运行 [start.cmd](tools/BluetoothConsole/start.cmd)，在浏览器打开终端显示的地址，选择 VG6328A 的 SPP 串口。手动输入 ASCII 命令时可用 CRLF 结尾。

| 命令 | 用途 |
| --- | --- |
| `GET`、`STATUS`、`PID` | 查看就绪状态、运行数据和三个控制环的目标／实测。 |
| `ENC` | 读取左右累计计数。可在电机动力断开且编码器保持供电时，比较单轮手转前后读数。 |
| `PARAM`、`LINE P`、`MODE3 P` | 分别回读通用、光电和分段参数。 |
| `SET KEY VALUE`、`SAVE` | 设置运行时参数并在停止循迹、关闭平衡后显式保存。退出平衡也可触发自动保存。 |
| `MODE 0`～`MODE 3`、`MAP`、`MODE3` | 切换模式，查看地图或分段状态。地图摆位用 `MPOS x y h`，位置为 mm，角度为 0.1°。 |
| `ENABLE`、`START`、`STOP` | 开启平衡、发车、结束循迹。正常停车后继续平衡。 |
| `DISABLE`、`ESTOP` | 关闭平衡和电机输出，操作时扶住车体。 |

启动时先初始化默认值，再由 `settings.c` 读取有效的已保存数据。当前源码的保存格式为 **VER=33**。车上实际生效值以固件回读为准，版本迁移和具体参数见调参手册。

## 维护入口

- 外设配置从 `BalanceCar.ioc` 入手，生成代码中的应用接入放在 USER CODE 区域。TIM1 的电机 PWM 由应用层管理。
- 添加 App 源文件时检查 `CMakeLists.txt`。修改可持久化结构时同时核对 `settings.c` 的版本和迁移。
- 修改命令或遥测字段时，核对固件解析、上位机适配器和已有日志用法。`tools/BluetoothConsole/adapters/mode3-parameters.mjs` 负责读取 MODE 3 头文件中的参数元数据。
- `tools/track/round_corners.py` 从赛道数据生成正式地图路径头文件。涉及 MODE 3 的地图或交接点时，同时检查其专用数据表和上位机地图表示。
- 硬件或赛道验收可沿 `records/` 中的日志和说明复核。源码具备某个模式与实车完成验证分别记录。

## 来源

`Drivers/` 保留 ST 和 ARM 组件及其许可。平衡控制参考江协科技平衡车教程。光电控制参考 TAOtao-66-hub/stm32-pd-line-follower 及《让小车沿线转得顺：循迹位置环 PID》，按本车的硬件和符号约定实现。网页控制台及早期 `STATUS`、`PID` 接口由同学提供。控制台组件版权与许可见 [LICENSE](tools/BluetoothConsole/LICENSE)。
