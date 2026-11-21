# BalanceCar 蓝牙调参台

浏览器里的 BalanceCar 调参界面。连接 VG6328A 的蓝牙 SPP 串口，显示三环 PID 曲线和设备状态，记录报文与 CSV，读取源码参数后下发到设备。

只用 Node.js 标准库和浏览器原生 API，不需要安装依赖。

## 运行

需要 Node.js 18 以上，桌面版 Chrome 或 Edge。

双击 `start.cmd`，或在当前目录执行：

    node server.mjs --open

默认地址是 http://127.0.0.1:8765 ，终端会打印实际地址。

连接方式选「蓝牙 SPP / COM 串口」，波特率 115200，选 Windows 里已配对的 VG6328A 串口。

## 使用

1. 连接后先显示设备状态。`开启平衡` 使能，`开始循迹` 开始并自动采集。
2. 采集时画角度环、速度环、转向环。虚线是目标，实线是实测；转向环比较的是目标速差和实际速差。
3. `暂停画面` 固定当前视图，拖动时间轴回看；`停止采集` 后仍可回看。
4. 每轮记录写到 `logs/`，页面提供 `status.log` 下载；有曲线样本时还有 `pid.csv`。
5. `下发配置` 读取 `../../App/param.c` 和 `../../App/line_track.c`，把源码里的参数依次 `SET` 到设备 RAM。改完源码参数后点一次。

## 文件

- `adapters/balance-car.mjs`：BalanceCar 的串口、状态、曲线和按钮定义。
- `adapters/car-protocol.mjs`：VG6328A 串口参数、`STATUS` / `PID` 解析和 `SET` 下发。
- `lib/`：连接、采集和绘图，和具体小车无关。
- `logs/`：运行后生成，已在 `.gitignore` 里排除。

参数文件路径按当前目录结构写死。如果把本目录移出 `tools/`，改 `balance-car.mjs` 里的 `files`。
