# BalanceCar 光电管平衡车

2026 智能汽车竞赛校内选拔项目。STM32F103C8T6，DRV8833 驱动两路 N20 电机，五路 TCRT5000 循迹，VG6328A 蓝牙在线调参。控制分三环：角度 100Hz，速度 20Hz，转向 20Hz。

## 目录

```
BalanceCar/
├── BalanceCar.ioc              CubeMX 工程配置（时钟已同步到 HSE 72MHz）
├── CMakeLists.txt              构建入口：源文件清单 + 编译选项
├── CMakePresets.json           Debug(-O0) / Release(-Os) 预设；**烧录用 Release**
├── STM32F103XX_FLASH.ld        链接脚本；FLASH 只给 63K，最后一页留给参数
├── startup_stm32f103xb.s       启动文件
│
├── App/                        ★ 全部手写代码（14 个模块）
│   ├── app_main.c/.h           调度：10ms 控制拍；三环调用顺序；★两种循迹模式的唯一仲裁点
│   ├── app_config.h            硬件常量（PWM 周期、限幅、保护阈值），不放可调参数
│   ├── param.c/.h              全部可调参数（含地图循迹的 M_* 六项），掉电靠 settings 保存
│   ├── motor.c/.h              TIM1 四路 PWM → DRV8833，负占空比 = 前进
│   ├── encoder.c/.h            TIM2/TIM3 编码器（TI12 四倍频），右轮取反
│   ├── photoelectric.c/.h      五路 TCRT5000 → 位图 / 加权偏差 / 丢线标志
│   ├── imu_bmi320.c/.h         I2C 读 BMI320，初始化重试、总线恢复、零偏标定
│   ├── attitude.c/.h           互补滤波 → 俯仰角与角速度
│   ├── pid.c/.h                位置式 PID（条件积分、微分作用在测量值、OutOffset 死区补偿）
│   ├── balance.c/.h            角度环 100Hz + 速度环 20Hz + 转向环 20Hz → 左右占空比
│   ├── line_track.c/.h         ★循迹方式一：纯感知（五路光电 PD + 丢线搜索 + 环岛）
│   ├── map_track.c/.h          ★循迹方式二：预建图（里程+陀螺推算 → Pure Pursuit，可选光电闭环）
│   ├── led.c/.h                PC13 软件 PWM 状态指示（待机/平衡/循迹/停止/故障）
│   ├── comm.c/.h               蓝牙命令解析、环形缓冲中断收发、STATUS/PID 遥测
│   └── settings.c/.h           参数掉电保存（Flash 最后一页，magic+版本+校验）
│
├── Core/                       CubeMX 生成，只动 USER CODE 区域
│   ├── Src/  main.c, gpio.c, i2c.c, tim.c, usart.c, stm32f1xx_it.c…
│   └── Inc/  main.h, stm32f1xx_hal_conf.h…
│
├── Drivers/                    ST / ARM 官方文件，不改
│   ├── STM32F1xx_HAL_Driver/   HAL 驱动
│   └── CMSIS/                  Device + Include（DSP/Lib/NN 已在 .gitignore 排除）
│
├── cmake/                      gcc-arm-none-eabi 工具链文件 + CubeMX 源文件清单
│
├── tests/                      主机侧单元测试（不需要硬件）
│   ├── test_control.c          6 组断言：PID、驱动符号、光电、循迹、地图推算
│   ├── run_host_tests.ps1      gcc 直接编译控制模块并跑断言
│   └── stubs/                  主机侧的 HAL/GPIO 桩
│
└── tools/                      上位机（PC 端）
    ├── BluetoothConsole/       ★网页版控制台（同学维护）：调参、发车、赛道可视化、串口助手
    │   ├── index.html / server.mjs / start.cmd
    │   ├── adapters/           本项目协议与面板：BalanceCar 适配器、赛道中心线
    │   ├── lib/                串口传输、遥测绘图、样式
    │   ├── runtime/            自带的 node.exe
    │   └── logs/               采集的 CSV/日志（已 .gitignore）
    ├── track/                  ★赛道中心线模型：track.json（米制坐标）+ dxf + png
    └── BalanceCarControl.cs/.exe   旧的 C# 上位机，备用
```

**两条循迹路径的关系**（这是本工程最需要看懂的一点）：

```
             ┌── line_track.c   纯感知：五路光电 → PD → 目标速差
   app_main ─┤                                    ↘
             └── map_track.c    地图  ：里程+陀螺 → Pure Pursuit → 目标速差
                                                          ↓
                                       Balance_SetLineSteer/Speed（同一接口）
                                                          ↓
                                              balance.c 转向环 → DRV8833
```

两者输出**同样的单位**，所以 `balance.c` 完全不参与选择；切换只发生在 `app_main.c` 的一处 `if`。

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
- TIM1 在 `motor.c` 里初始化，没有写进 `.ioc`；`.ioc` 时钟已同步到 HSE×9=72MHz。重新生成 CubeMX 代码时检查这两处。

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

五路光电每 2ms 采样一次，做 3 帧多数表决；位置按加权质心算，范围 -100 到 +100，中心死区 10。

- 转向量由位置 P、微分 D、陀螺阻尼和车头朝向积分四项相加。偏差大时 P 增益翻倍，过弯、急弯再按位图放大。
- 差速限幅：常态 1.9 倍目标速度，内轮还剩 5% 速度；过弯和丢线搜索时放到 3.0 倍，允许内轮短暂反转，用原地转把角度转够。
- 丢线：上次压的是内三路时按探头间隙处理，位置冻结，不判丢线。否则 120ms 后进入 LOST，满舵搜索，按弯型在 80° / 135° 掉头；8s 找不到就停车原地平衡。
- 环岛入口按“位图有洞”判定，命中后强制转向 400 计数，冷却 800 计数。
- 弯道减速连续，|pos|=100 时减掉 45% 基础速度，回正时每 10ms 放 0.3。

实现要点：

- PID 按固定周期计算，不按 dt 归一化；微分作用在测量值上，目标突变不会打微分项。
- 速度环比角度环慢 5 倍，避免两环同频震荡。
- 角度环输出有 43 个百分点的静摩擦补偿，本车起转门槛约 55%。
- 速度环取 5 个控制周期的平均速度，相当于 50ms 窗口。

## 参数

三环增益、IMU 零点和保护角在 `App/param.c`，循迹参数在 `App/line_track.c`。`SET KEY VALUE` 立即生效，退出平衡时自动存 Flash，也可以发 `SAVE`；`LINE P` 打印全部循迹参数。

常用默认值：

| 组 | 参数 |
|---|---|
| 角度环 | `A_KP` 3.0、`A_KD` 9.0、`A_OFFSET` 43、`FALL` 64 |
| 速度环 | `S_KP` 0.6、`S_KI` 0.015 |
| 转向环 | `TURN` 2.5、`T_KI` 0.3 |
| 循迹 | `L_KP` 0.08、`L_KD` 2.0、`L_DA` 0.05、`L_KDYAW` 0.06、`L_BASE` 8、`L_LOSTMS` 120、`L_SEARCH` 28 |

完整默认值看源码。`SET` 还支持 `FALL`、`PZERO`、`PSIGN`、`PAXIS` 和所有 `L_` 开头的参数；非循迹时的速度目标用 `SET TSPEED n`。

## 命令

USART1，115200 8N1，命令以 `\r\n` 结尾，ASCII。上电先 `GET` 看 IMU 是否就绪，扶正后 `ENABLE` 进入平衡，`START` 开始循迹。

| 命令 | 作用 |
|---|---|
| `GET` / `STATUS` | 打印单行状态 |
| `PID` | 三环目标 / 实际值和时间戳 |
| `ENABLE` / `E` | 进入平衡 |
| `DISABLE` / `D` | 退出平衡，电机停 |
| `START` / `STOP` | 开始 / 停止循迹，带斜坡；STOP 后继续直立 |
| `LINE ON` / `LINE OFF` | 单独开关循迹 |
| `LINE RESET` | 复位循迹滤波器并重新软起步 |
| `LINE` / `LINE P` | 打印循迹实时状态 / 参数 |
| `SET KEY VALUE` | 改参数 |
| `ZERO` | 把当前俯仰角设为零点 |
| `SAVE` | 把当前参数写入 Flash；平衡中 / 循迹中会拒绝 |
| `MODE 0` / `MODE 1` / `MODE 2` | 切换循迹方式：0 纯感知 / 1 地图开环 / 2 地图+光电闭环 |
| `MAPC` | 清空地图路径缓冲 |
| `MAPP x y` | 追加一个路径点（**mm**，int16，坐标系与 `tools/track/track.json` 一致） |
| `MPOS x y h` | 设置起跑位姿：位置(mm) 与朝向(**0.1°**，逆时针为正)。**没手工下发路径时，会按这个位置自动选中最近的环线与线段** |
| `MAP` | 打印地图循迹状态：`MODE RDY N WP FIN X Y HD ODO K ST SP` |
| `MILEC` / `MILE` | 里程标定：清零 / 回读 `CNT`（原始计数）和 `MM`（按当前 CPM 折算） |
| `CALGYRO` | 标定陀螺零偏，静止、未使能，约 1s |
| `RECOVER` | 重新初始化 IMU 和 I2C |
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

`tools/BluetoothConsole` 是网页版控制台，顶栏分「调参」和「串口」两个视图。双击 `start.cmd`，用桌面版 Chrome 或 Edge 打开终端地址，选 VG6328A 的 SPP 串口即可。

调参视图能开关平衡和循迹、发车与急停、切光电／地图／混合模式、看状态和三条控制环曲线、记录 CSV、在赛道图上点选起点；改完 `App/param.c` 或 `App/line_track.c` 后点「下发配置」，会读这两个文件并逐条发 `SET`，只写 RAM，从平衡状态停止时固件自动写 Flash。串口视图就是普通串口助手，手动发命令、看收发和字节数。用法见 `tools/BluetoothConsole/README.md`。

`tools/BalanceCarControl.exe` 是旧的 C# 上位机，保留作备用；它的参数表里没有 `L_KDYAW`，用旧版时这一项要单独发 `SET`。

`GET`、`STATUS` 和 `PID` 的回执字段见 `comm.c`。未使能平衡时 `PID` 的 `V=0`。

## 预建图循迹（map_track）

除了纯感知循迹，还有一条基于**赛道地图 + 里程/陀螺推算**的循迹路径，两者输出同样的
「目标速差 + 目标速度」，由 `app_main.c` 里唯一的一处仲裁选择，`balance.c` 不参与。

| 模式 | 用了什么 | 特点 |
|---|---|---|
| `MODE 0` | 五路光电 | 现有方案，绝对参考但**没有预瞄** |
| `MODE 1` | 里程 + 陀螺 + 地图 | 纯开环，**会因航向漂移越走越偏**，用于验证推算精度 |
| `MODE 2` | 上面两者 | 地图给**前馈**（提前知道要转弯），光电给**横向闭环** |

### 算法

```
位姿：Δs = (SL+SR)/2 / CPM ；θ += GZ·dt ；x,y 按 θ 投影
前视：沿路径找第一个与车距离 ≥ Ld 的点
曲率：把「车→前视点」转到车体系取左向分量 left
      κ = 2·left / Ld²            （小角近似，不需要 atan2）
差速：ω = v·κ ；目标速差 = −ω·轮距·CPM/100   （负号：ω>0 是左转，steer>0 是右转）
闭环：MODE 2 时 目标速差 += Kpos · pos
```

**为了不引入 libm（`sinf/cosf/atan2f` 会多占约 9KB Flash），三角函数用 64 段查表，
曲率用向量法。** 所以本工程烧的是 **Release(-Os)** 构建：
Debug 下装不下 63K，Release 只有 51892 B（80%）。

### 几何校验（按 `tools/track/track.json` 实测数据）

| 环岛 | 节点 | 边长 | 顶点转角 |
|---|---|---|---|
| 左 | 6 | 0.273 ~ 0.376 m | −45.5° ~ −87.0°（合计 −360°） |
| 右 | 6 | 0.319 ~ 0.346 m | +47.0° ~ +68.7°（合计 +360°） |

差速限幅 `0.8×v` 下**最小转弯半径固定为 `轮距/0.8 = 195/0.8 ≈ 244 mm`**（与速度无关）。
在 0.30 m 的边上转 60° 需要 R ≈ 286 mm —— **可行但余量只有 17%**，
纯开环会在顶点切掉约 40 mm，这也是必须叠光电闭环（`MODE 2`）的原因。

### 新增参数（`SET` 可调、`SAVE` 可存）

| KEY | 含义 | 备注 |
|---|---|---|
| `M_CPM` | counts/mm，里程当量 | **实测 3.410**：手推 1470mm×6 次取均值（标准差 0.78%） |
| `M_TRACK` | 轮距 mm | **实测 195**（左右轮接地点中心距） |
| `M_LD` | 前视距离 mm | 太小画龙、太大抄近道 |
| `M_KFF` | 地图前馈权重 0~1 | 小一点让光电多纠正 |
| `M_KPOS` | 光电横向增益 | 只在 `MODE 2` 生效 |
| `M_SPEED` | 地图模式基础速度 | 曲率大时自动降速 |

## 构建与烧录

需要 CMake 3.22 以上、Ninja、arm-none-eabi-gcc，烧录另需 OpenOCD。`cmake/gcc-arm-none-eabi.cmake` 按 `arm-none-eabi-` 前缀找编译器，工具链的 `bin` 要加进 PATH。

    cmake --preset Release
    cmake --build --preset Release

产物在 `build/Release/`，包括 `.elf`、`.hex`、`.bin`。`Release` 预设用 `-Os`；`Debug` 用 `-O0`，Flash 装不下，只用于调试。`Drivers/CMSIS` 里的 DSP、Lib、NN 等未用组件没有进仓库，不影响编译。

烧录用 ST-Link，接 SWDIO、SWCLK、GND、3V3。烧录前断开电机电源。

    openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "adapter speed 1000" -c "program build/Release/BalanceCar.elf verify reset exit"

看到 `Verified OK` 表示写入并校验通过。

主机侧测试不需要硬件，用主机 gcc：

    powershell -ExecutionPolicy Bypass -File tests/run_host_tests.ps1

脚本用 gcc 编译 5 个控制模块，跑 5 组测试，覆盖静摩擦补偿、限幅和测量值微分、电机方向与转向反馈、五路光电全部位图与循迹丢线 / 起停斜坡、位置微分、PID 遥测。当前全部通过。

## 现状

截至 2026-11-21 晚：

- 直道、120° 弯、十字、连续多个 120° 弯和 90° 直角弯能跑，90° 弯通常要丢线找回一次到两次；环岛能进，完整跑出还没验证。弯道找回后还有小幅摆动。
- 角度环能站住，仍有前后漂移和偶发高频抖；速度环已闭环，未整定。
- 光电板在车体正下方，没有预瞄距离。直角弯必须开到弯口才看得见，看见就要转，转的过程会丢线。软件只能优化找回后的收敛，硬件上前移 3~5cm 或加一路朝前探头更彻底。
- 参数可以在退出平衡时自动存 Flash，也可以发 `SAVE`；`.ioc` 时钟已同步到 72MHz。
- Flash 余量很小，加功能前先看编译输出的 size。

下一步：

1. 腾 Flash 空间，新功能先砍低价值代码。
2. 改 90° 弯的找线策略：转过 90° 后减速慢扫，替代固定 135° 掉头。
3. 硬件侧把光电板前移，或加一路朝前探头。

## 其他

- `Drivers/` 是 ST 和 ARM 的官方文件，遵循各自许可，不改。`Core/` 只动 USER CODE 区域，手写代码都放 `App/`。
- 控制结构参考江协科技平衡车教程和 TAOtao-66-hub/stm32-pd-line-follower，循迹速差闭环参考掘金《让小车沿线转得顺：循迹位置环 PID》，代码按本车硬件和符号重写。
- `tools/BalanceCarControl`（C#）和 `tools/BluetoothConsole`（网页版），以及固件里的 `STATUS`、`PID` 接口由同学提供，2026-11-21 合入。
