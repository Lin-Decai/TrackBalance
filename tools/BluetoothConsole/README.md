# kimy Device Console

### 让 AI 一键适配设备，在浏览器里直接调试

面向电赛智能小车、电机实验台和传感器节点等设备的多协议调试控制台。可通过串口或 BLE 现场接入，也可经 TCP/UDP 或 WebSocket 远程连接网络设备，查看状态与实时曲线、读写参数、发送指令，并保存报文和采样数据。

把协议文档、固件源码或通信日志交给 AI Agent，再复制「完整适配器」或「简易适配器」提示词。Agent 会先研究项目代码和已有资料，生成设备适配层；资料缺少关键协议时会列出待确认项。

浏览器界面和本地 Node.js 服务均使用原生 API，无需安装 npm 依赖。

## 本项目：BalanceCar

`adapters/balance-car.mjs` 是这台自平衡循迹小车的适配器，界面只有它一个项目。

- 连接：VG6328A 透传，选「串口（USB／COM／蓝牙 SPP）」，115200；另注册了 `ble`，三个 UUID 留空时自动匹配 Nordic UART 或 FFE0/FFE1。连接区固定在页面最顶端。
- 回读：`STATUS` + `MAP` + `PARAM` + `LINE P`，参数键就是固件 `SET` 认的名字（`A_`／`S_`／`T_`／`M_`／`R_`／`L_`）。
- 写入：逐条 `SET 键 值`，写完控制台自动回读，参数面板显示设备真实值。
- 页面：顶部切「调参 / 串口」。调参页先选运行模式；PID 三环调参和循迹调参（再分光电/地图/混合）各自进入独立状态空间，只有地图/混合出现赛道图。串口页是独立收发窗格，和调参页共用连接。
- 赛道：`adapters/track.mjs` 里有两条中心线，由 `tools/track/round_corners.py` 从 `track.json`（大赛道）和 `track_small.json`（调试矩形）生成。地图/混合页的「小赛道/主赛道」是带设备回执的开关，**点一下就发 `TRACK 0|1`**，不等到点赛道图；「逆时针/顺时针」只本地改点图朝向。点中心线仍会先确认 TRACK 再发 `MPOS`。CALGYRO 在发车前、关闭平衡后可用。
- 采集：进入任一实时页会**自动开始记录**，地图摆位、TRACK/MPOS、发车、运行和停车都在同一份日志里；切参数页/诊断页不会中断。用户点「停止采集」才结束并保存，不需要先手动点「开始采集」再摆位。

## 给使用者

### 启动

需要 Node.js 24。Windows 用户可双击 `start.cmd`，脚本优先运行项目中的 `runtime/node.exe`，否则使用系统安装的 Node.js。也可在项目目录运行以下命令。

```sh
node server.mjs
```

用桌面版 Chrome 或 Edge 打开终端显示的本机地址，默认是 `http://127.0.0.1:8765`。如果默认端口被其他程序占用，服务会尝试 `8766`。可用 `DEVICE_CONSOLE_PORT` 指定端口，用 `DEVICE_CONSOLE_LOGS` 指定日志目录。修改适配器后重启服务并刷新页面。

### 工作原理

```mermaid
flowchart LR
  UI[浏览器组件] --> A[设备适配器]
  A --> T[传输与协议编解码]
  T --> D[设备]
  D --> T
  A --> V[共享设备状态]
  V --> UI
```

主程序负责界面、连接、采集和日志。适配器负责把设备协议转换成统一的状态和操作。设备参数、滑块、开关和工况点共用适配器写入流程，写入后固定回读设备状态，再同步所有组件。

### 让 Agent 接入设备

1. 直接复制下面的完整或简易提示词，交给当前仓库中的 Agent。
2. Agent 会先阅读代码、README 和工作区中已有的设备资料，再自行研究适配方式。
3. 如果有未放入工作区的资料或额外要求，可自行补充到提示词末尾。

如果需求只是协议、设备参数、状态或控制方式不同，先让 Agent 修改适配器。适配器确实无法表达时，再新增通用组件；只有组件无法满足页面组织需求时，才新增面板。

### 完整适配器

```text
按照本仓库 README 中「给 AI Agent」部分的规范，先阅读项目代码和工作区或当前对话中的设备资料，自行了解项目后，为目标设备构建完整适配器并完成验证。
```

### 简易适配器

```text
按照本仓库 README 中「给 AI Agent」部分的规范，先阅读项目代码和工作区或当前对话中的设备资料，自行了解项目后，为目标设备构建简易适配器，只保留基础必需功能并完成验证。
```

## 给 AI Agent

以下部分是适配器实现契约。实现设备接入时以这些接口和现有代码为准，协议细节以用户提供的资料为准。

### 修改范围与入口

- `index.html` 和 `server.mjs` 都从 `adapters/index.mjs` 导入 `adapters`。单设备优先修改该文件。增加独立适配器文件时，更新这两个入口，让浏览器和本地服务使用同一份适配器映射。
- 适配器映射的键是项目 ID，值至少包含 `label`。按需提供 `transports`、`codec`、`channels`、`panels`、`status`、`write`、`sample`、`onFrame` 和 `command`。
- 不新增 npm 依赖。设备素材放在 `adapters/assets/`，通过 `new URL("./assets/file", import.meta.url)` 引用。

实现新需求时按此顺序判断：先看适配器回调和配置能否完成；现有组件无法表达所需交互时，再实现可复用组件；已有组件无法满足页面组织时，通过适配器的 `panels` 组合面板。不要把单个设备的协议和行为写进通用组件或主界面。

### 配置写入与回读

所有结构化配置写入都调用 `api.configure(changes)`。固定顺序如下：

1. 控制台标记被修改的配置项为待确认，并暂停其他配置写入。
2. 调用适配器唯一的 `write(api, changes)` 回调发送配置。`changes` 可包含多项配置，每项的值可以是数值、布尔值或文本。回调使用 `api.ask` 或 `api.send` 与设备通信。
3. 写入成功后调用 `status(api)`，读取设备当前状态。写入回执失败时也会尝试回读，以处理设备已应用但回执丢失的情况。
4. 将 `status` 返回的 `values` 合并到共享状态。调参区的设备值和绑定这些键的滑块、开关、图表随之更新。

`status(api)` 必须返回 `{ values, rows, running }` 中适用的字段。`values` 必须是对象，并包含需要同步的全部配置键。回读缺少待确认配置项时，控制台会保留待确认状态并重试状态查询。回读确认后恢复写入。部分写入失败且成功回读时，调参组件会保留仍与设备值不同的输入，供下次提交。

面板中的参数组件只登记数值参数。「读取设备」调用 `api.readback()`，「应用修改」将已改的参数合并为 `changes`，并调用一次 `api.configure(changes)`。普通滑块、开关和工况点的 `run(api, value)` 也应调用 `api.configure`。配置回调通过该入口写入并回读设备值。

设备主动上报可通过 `onFrame(frame, memory)` 返回 `{ status, values, sample }`。待确认的配置键不会被异步上报覆盖，最终以统一状态回读为准。

### 适配器回调

| 回调 | 用途 |
| --- | --- |
| `status(api)` | 读取设备状态，返回 `{ values, rows, running }`。连接时调用，采集期间按 `statusIntervalMs` 刷新，默认 500 ms。 |
| `write(api, changes)` | 配置的唯一协议写入口。校验并发送 `changes`，等待设备写入回执后返回。控制台随后自动调用 `status(api)`。回调中使用 `api.ask` 或 `api.send` 完成实际协议交互，不要在其中再调用 `api.configure`。 |
| `command(api, text)` | 解析控制台中的文本命令。识别为配置修改时调用 `api.configure(changes)`，普通操作可调用 `api.ask` 或 `api.send`。 |
| `sample(api)` | 采集期间读取一帧数据，返回 `{ points, tick }`。返回 `undefined` 跳过本帧，返回 `null` 停止轮询。 |
| `onFrame(frame, memory)` | 同步处理设备主动上报，可返回 `{ status, values, sample }`。不要声明为 `async`。 |
| `guidance(values, context)` | 返回工作区顶部那句下一步。`context` 含 `group / track / workspace / view / tracking / capture`。 |

控件的 `run(api, value)` 可以调用 `api.ask(command, parse, timeoutMs)` 等待回执。`parse(frame)` 返回 `undefined` 表示继续等待，返回其他值表示请求完成。`command` 设为 `null` 时只等待回执。`timeoutMs` 包含写入等待和回执等待。单个连接同一时间只能有一个 `api.ask` 请求。

用 `api.publish(values)` 合并状态，用 `api.log(text)` 记录事件，用 `api.progress(text)` 更新操作提示。`api.values` 是当前连接的共享状态，`api.memory` 在一次连接内共享，`api.signal` 用于取消操作。`api.send(command)` 按适配器编码发送，`api.sendRaw(bytes, label)` 原样发送 `Uint8Array`。`api.sources()` 读取适配器登记的项目文件。

### 连接与协议

| 配置 | 用法 |
| --- | --- |
| `transports.serial` | USB 串口、系统 COM 口或蓝牙 SPP。常用参数是 `baudRate`。浏览器使用端口选择器。 |
| `transports.ble` | 可配置 `service`、`write`、`notify`、`filters` 和 `chunkSize`。省略三个 UUID 时自动匹配 Nordic UART 或 FFE0/FFE1。 |
| `transports.tcp` | 提供 `host` 和 `port`。由本地 Node.js 服务连接设备。 |
| `transports.udp` | 提供对端 `host`、`port`，可选 `localPort` 接收设备主动上报。 |
| `transports.websocket` | 提供 `url`，可选 `protocols`。默认发送文本，设置 `binary: true` 时发送二进制。 |
| 自定义连接 | `open({ receive, lost, signal })` 返回 `{ name, write(bytes), close() }`。收到字节调用 `receive(bytes)`，意外断开调用 `lost(reason)`。 |
| `codec` | 默认是 UTF-8 换行文本。自定义时提供 `encode(payload)` 和 `decoder(emit)`，解码出完整帧后调用 `emit(frame)`，可选 `format(value)` 定义日志文本。 |

串口文本输入在提供 `command` 回调时由适配器解析；未提供时直接透传文本。十六进制输入按原始字节发送，适配器提供 `status` 时发送后会回读状态。配置命令应由适配器解析后调用 `api.configure`。

### 面板与组件

用 `panels` 数组登记面板，`modules` 对象按 ID 配置组件。也可在顶层登记 `modules` 后由面板引用。

| 组件 | 配置要点 |
| --- | --- |
| `curve` | 用 `channel` 指定通道，可设 `windowMs`、`gapMs`、`unit` 和 `series`。 |
| `value`、`bar`、`table` | 数据源 `source` 可用共享状态键或 `{ channel, series }`。条形图可设 `min`、`max`，表格以 `rows` 登记。 |
| `status`、`console` | 状态组件显示 `rows`。控制台显示收发日志，可设 `open: true` 默认展开。 |
| `note` | 静态说明，写 `text`，用于解释"这一步会发生什么"。 |
| `stack` | 把若干模块叠成一栏；可设 `columns`、`card`、`label`、`fill`、`rows`。`card` 合并为一张面板，`rows` 直接写 `grid-template-rows`（例如 `"minmax(0,1fr) 190px"`）。 |
| `alarms` | `source` 指向共享状态中的告警数组。告警可含 `id`、`code`、`label`、`severity`、`message`、`timestamp`、`active`、`acknowledged`。等级为 `critical`、`warning` 或 `info`。可提供 `acknowledge(api, alarm)`。 |
| `parameters` | 用 `parameters` 登记 `{ key, label, min, max, step, unit }`，面板显示设备值和新值输入框，支持批量应用修改。键不能重复。适配器需实现 `write` 和完整 `status.values`。 |
| `diagnostics` | 自动显示连接状态、收发字节与帧数、请求超时、解析错误、写入失败和响应延迟。 |
| `button` | 点击执行 `run(api)`。可设 `stop: true`、`motion: true`、`enabledWhen(values)` 和 `record`。配置修改应走 `api.configure`。 |
| `normally-open`、`momentary` | 按下和松开分别向 `run(api, value)` 传入 `true`、`false`。 |
| `normally-closed` | 按下和松开分别传入 `false`、`true`。 |
| `toggle`、`slider` | 交替按键可设 `initial`；`labelOf(value)` 把**下一步动作**写到按钮上（停着显示「发车」、跑起来显示「停车」；大赛道显示「小赛道」、小赛道显示「主赛道」；逆时针显示「顺时针」）。滑块可设 `min`、`max`、`step`、`initial`、`unit` 和方向。绑定键应是 `status.values` 中的配置项。 |
| `xy` | 可用常量、共享状态键或采样通道配置点和线。交互回调收到 `{ id, kind, label, x, y }`，配置修改应走 `api.configure`。 |
| `image`、`svg` | 素材放在 `adapters/assets/`。项目内 SVG 可通过 `new URL(..., import.meta.url)` 引用。 |

按键加 `local: true` 就只在界面里生效：不连设备也能点，值不存进会话，`run` 收到的 `api` 是 `undefined`（只能用来切显示、改样式，发命令的按键不要加）。

用面板的 `position` 选择 `workspace`（主区，旧名 `main`）、`sidebar`、`footer` 或 `topbar`，用 `columns` 和 `mobileColumns` 指定列数。组件可设 `wide: true` 占整行，或用 `span` 指定跨列数。图片样式可配置宽高、对齐、背景和 `fit`。

### 状态空间（先选模式再出页面）

适配器用 `workspaces` 声明两级模式，界面据此生成模式栏、落地页和顶栏动作，不再把采集/参数/赛道图固定成常驻页：

```js
workspaces: {
  primary: [
    { id: "pid", label: "PID 三环调参", hint: "只开平衡，不发车" },
    { id: "track", label: "循迹调参" },
  ],
  tracking: [
    { id: "photo", label: "光电", mode: 0, workspace: "photo" },
    { id: "map", label: "地图", mode: 1, workspace: "map" },
    { id: "hybrid", label: "混合", mode: 2, workspace: "hybrid" },
  ],
  device: { label: "诊断", workspace: "device" },
},
setTrackMode(api, mode) { /* 点循迹来源时下发 MODE */ },
```

- 面板用 `workspace` 归到某个状态空间，用 `view: "live" | "params"` 区分实时页和参数页；顶栏面板用 `slot: "device" | "mode"` 和 `workspaces: ["*" | "photo" | ...]` 决定常驻/条件出现。
- 初始不选中模式，先显示「选择运行模式」；点循迹后才出现三个循迹来源，选完才出对应页面。
- `guidance(values, context)` 按 `context.workspace / view / tracking` 返回顶部那句下一步。
- 模式按钮在 `values.runOn` 时锁住；`发车/停车` 只属于循迹实时页，但如果设备在跑，其它页面也会保留「停车」入口。
- 省略 `workspaces` 时，所有面板按旧方式放在一个工作区，旧的单层适配器仍可用。

### 页面切换与串口页

顶栏「调参 / 串口」由 `index.html` 控制：调参页显示状态空间，串口页复用同一条连接。

- 主窗格是**手动收发**：左「发送 · 手动命令」，右「接收 · 手动命令回执」，各自带字节数、复制、清空，底部是发送行。
- 调参页自己的轮询/状态/参数回包（STATUS、MAP、PARAM、PID 等）归到下方可折叠的「系统自动报文」栏，不和手敲命令的回执混在一起；系统栏也有字节数、复制、清空。
- 串口页打开时暂停调参页轮询；切页后先把手动回执归零，用户下一次手敲发送才进入手动回执模式。终端模块是 `lib/terminal.mjs`，不需要适配器额外提供接口。

### 验收清单

- 运行 `node --check adapters/index.mjs`，并检查其他修改过的 `.mjs` 文件。
- 启动 `node server.mjs`，在浏览器连上设备，检查状态回读、配置写入和面板排布。
- 一次应用多项参数，确认 `write(api, changes)` 收到修改项，参数框、滑块等绑定组件随后显示回读值。
- 模拟部分写入失败，检查回读后仍有差异的输入可重试。回读缺少待确认的配置键时，检查待确认提示与回读重试。
- 只有用户要求并提供实物设备时，才进行硬件连接验证。
