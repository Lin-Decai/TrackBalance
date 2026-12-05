# TrackBalance 蓝牙控制台

控制台通过经典蓝牙串口读取车辆状态、设置起跑位姿、调整参数并保存实测日志。界面运行在桌面浏览器中，本机 Node.js 服务负责提供页面及保存日志。

## 启动与连接

1. Windows 下将电脑与 VG6328A 配对，确认系统分配了可用的 SPP 串口。
2. 在本目录双击 `start.cmd`，或使用 Node.js 24 执行 `node server.mjs`。
3. 用桌面 Chrome 或 Edge 打开终端显示的本地地址，默认是 `http://127.0.0.1:8765`。端口冲突时服务会尝试 8766。
4. 在网页里选择「串口（USB／COM／蓝牙 SPP）」，选择对应端口并设为 **115200 baud**。在串口页发送 `PARAM` 或 `STATUS`，确认收到固件回执。

| 环境变量 | 作用 |
|---|---|
| `DEVICE_CONSOLE_PORT` | 本地网页端口 |
| `DEVICE_CONSOLE_LOGS` | 日志输出目录，默认 `logs/` |

## MODE 2 从摆车到发车

![MODE 2 地图与方向选择](../../docs/images/mode2-track.png)

1. 在调参页选择「混合」，确认回执为 `OK MODE 2 map+photo`。
2. 选择主赛道和行驶方向。方向选择用于生成点图时下发的车头朝向。
3. 在地图上点击与实物相符的起跑位置，检查回传位置和车头方向。控制台通过 `MPOS` 下发位姿，`MAP` 里的 `RDY=1` 表示已具备路径和起跑位姿。
4. 扶正车体后发车。当前主项目的 MODE 2 会继续绕闭合赛道，使用 `STOP` 主动结束循迹。需要立即切断电机输出时用 `ESTOP`，车体会失去平衡支撑。

## 参数读写

![MODE 2 参数页，截图时尚未连接实车](../../docs/images/mode2-tuning.png)

| 操作 | 指令示例 | 如何确认 |
|---|---|---|
| 设置基础速度 | `SET M_SPEED 6.0` | 从 `PARAM` 回读 `M_SPEED` |
| 设置地图转向增益 | `SET M_KFF 1.0` | 从 `PARAM` 回读 `M_KFF` |
| 设置闭环光电纠偏 | `SET M_KPOS 0.10` | 从 `PARAM` 回读 `M_KPOS` |
| 保存到 Flash | `SAVE` | 关闭平衡并停止循迹后发送，等待 `OK SAVE` |

参数页把用户输入和设备回读分开。应用修改后，以固件回执与随后回读的数值为准。MODE 3 有独立参数页，固件源码提供默认值，已连接设备提供当前值。MODE 2 的参数解释见 [底盘和循迹调参手册](../../docs/tuning/mode0-2.md)。

## 遥测与日志

进入实时页会开始采集。建议在摆位和发车之前进入实时页，完成后点击「停止采集」。每轮日志通常包含：

- `status.log`：时间戳、收发方向和协议文本，用于回溯位图、命令回执和地图状态。
- `pid.csv`：用于绘制控制器目标、测量和输出的采样数据。

复盘 MODE 2 时可先看 `MAP` 回执中的 `WP`（路段索引）、`ODO`（推算里程）、`SP`（目标速度）、`ST`（目标轮速差）和 `CAL`（圈末校准比值）。比赛计时以现场计时门的两次通过为准。

## 代码入口

### 常见问题

- 找不到串口时，先确认 Windows 已给设备分配 SPP 串口，并关闭占用同一串口的串口助手。
- 已连接但无回执时，核对端口、115200 波特率和主板电源，再从串口页发 `STATUS`。
- 发车被拒绝时，读出原始错误回执。先核对模式、地图 `RDY` 状态和车辆起跑朝向。
- 写入未反映在当前值时，先看 `SET` 回执，再发 `PARAM` 或对应模式的参数读取指令。连接中断时，应在重连后重新读取。

### 实现文件

| 文件 | 职责 |
|---|---|
| [index.html](index.html) | 浏览器入口 |
| [server.mjs](server.mjs) | 本地服务和日志保存 |
| [adapters/balance-car.mjs](adapters/balance-car.mjs) | 车辆协议、参数、地图操作及页面配置 |
| [adapters/mode3-parameters.mjs](adapters/mode3-parameters.mjs) | MODE 3 参数定义读取 |
| [App/communication/comm.c](../../firmware/App/communication/comm.c) | 固件命令和遥测字段 |

控制台组件的许可与版权声明见 [LICENSE](LICENSE)。
