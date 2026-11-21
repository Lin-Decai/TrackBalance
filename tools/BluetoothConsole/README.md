# BalanceCar 蓝牙调参台

浏览器里的 BalanceCar 调参界面。连接 VG6328A 的蓝牙 SPP 串口，显示三环 PID 曲线、设备状态和电机输出，记录报文与 CSV，读取源码参数后下发，也可以写入 Flash 保存。

只用 Node.js 标准库和浏览器原生 API，不需要安装依赖。

## 运行

需要 Node.js 18 以上，桌面版 Chrome 或 Edge。

双击 `start.cmd`，或在当前目录执行：

    node server.mjs --open

默认地址是 http://127.0.0.1:8765 ，终端会打印实际地址。

连接方式只有「蓝牙 SPP / COM 串口」，波特率 115200。先在 Windows 里配对 VG6328A，再在浏览器的串口列表里选它。

## 界面

- 运行控制：开启/停止平衡、开始/停止循迹、下发配置、保存参数。
- 循迹调试：基础速度滑块直接发 `SET L_BASE`；速度环采样表显示目标和实测；下面三条曲线是角度环、速度环、转向环。虚线是目标，实线是实测。
- 设备监控：左右电机输出条、设备状态、原始收发报文。

点「开始采集」后按 `PID` 回执画曲线，点「开始循迹」也会自动开始采集。暂停画面、拖动时间轴可以回看本轮数据。

## 调参

1. 改 `../../App/param.c` 或 `../../App/line_track.c` 里的数值。
2. 点「下发配置」，逐条发 `SET`，共 33 项，包含 `L_KDYAW`。只写 RAM，掉电丢失。
3. 停止平衡、停止循迹后，点「保存参数」发 `SAVE` 写入 Flash。平衡中或循迹中会返回 `ERR busy`。

每轮记录写到 `logs/`，页面提供 `status.log` 下载；有曲线样本时还有 `pid.csv`。

## 文件

- `adapters/balance-car.mjs`：BalanceCar 的串口、状态、面板、曲线和按钮定义。
- `adapters/car-protocol.mjs`：VG6328A 串口参数、`STATUS` / `PID` 解析和 `SET` 下发。
- `lib/`：连接、采集、绘图和面板模块，和具体小车无关。
- `logs/`：运行后生成，已在 `.gitignore` 里排除。

参数文件路径按当前目录结构写死。如果把本目录移出 `tools/`，改 `balance-car.mjs` 里的 `files`。
