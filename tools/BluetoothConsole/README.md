# BalanceCar 控制台

顶栏左边切「调参 / 串口」，右边常驻连接状态、急停和主题。调参视图通过项目适配器注册面板，在每个面板中放入曲线、图表、控件和状态，界面负责连接、实时绘图、历史回看、记录报文和导出 CSV。使用原生 JavaScript 和 Node.js 标准库。

## 使用

1. 双击 `start.cmd`，用桌面版 Edge 或 Chrome 打开终端显示的地址。仓库自带 `runtime\node.exe`，不需要安装 Node。默认端口为 `8765`，旧版服务占用时改用 `8766`。
2. 在左侧「连接设备」选连接方式，点「选择并连接串口」，在浏览器列表中选设备。小车经 VG6328A 透传，在系统里表现为一个已配对的蓝牙 SPP／COM 串口。
3. 点「开启平衡」扶正车辆；点「发车」会自动开启平衡并起步。两个都是带状态的开关：连上后按钮显示当前状态（开启平衡／关闭平衡、发车／停车）。
4. 主区三个页签——「平衡调参」看三环曲线和实时读数，「循迹与赛道」选三种循迹来源并在地图上摆位，「设备状态」看 14 项状态和原始报文。主区顶部的一句话提示会按当前设备状态告诉你下一步。
5. 点右上「开始采集」，或点「发车」，都会开始记录。虚线是目标值，实线是实测值。点「暂停画面」可固定当前画面，拖动时间轴回看；「回到实时」恢复跟随。
6. 点「停止采集」后仍可回看本轮数据。本轮记录会保存到 `logs/` 的独立目录。页面提供 `status.log` 和 `pid.csv` 下载链接。有通道样本时生成 CSV。

顶栏「急停」始终可见，立即断电机并退出平衡，车会倒下；侧栏「停车」是软停，只退循迹并保持直立。「下发配置」读取 `App/param.c` 和 `App/line_track.c`，把 39 项参数逐条 `SET` 到运行内存；要掉电保存再点「保存参数」。这两项在平衡或行驶时不可用。

「光电 / 地图 / 混合」三个按钮只切换**循迹来源**，不会让车动；发车仍然要点「发车」（`START`），停车点「停车」（`STOP`），地图模式下同样有效。运行中切换来源会被拒绝，需先停车。

侧栏顺序按操作流程排列：连接设备 → 运行控制 → 运行模式 → 标定 → 参数。侧栏吸顶并独立滚动，主区滚到曲线或赛道图时，连接、平衡、发车仍留在屏幕上。操作结果统一显示在底部浮层，不会跑到侧栏顶端。窄屏时侧栏移到主区上方。

「循迹与赛道」顶行是方向和车速／里程／路段，下面左栏是基础速度和光电偏差，右侧两栏是按 `tools/track/track.json` 画出的赛道图，地图尽量放大。先点「方向」切换顺时针／逆时针，再点中心线上的位置，就把车摆到该点、朝向沿该段中心线，发一条 `MPOS x y h`（毫米、0.1°）。浅灰线是平滑后的实际中心线，沿线箭头表示当前行驶方向；采集时「车」点跟随地图推算位姿移动。

## 串口视图

顶栏点「串口」切过去，跟普通串口助手一样：左边「发送」窗格是你发出去的命令，右边「接收」窗格是设备的回执，各自带字节数，右上角各有一组「复制」和「清空」；底下是输入框和发送。

两个视图共用同一条连接——先在「调参」里连上设备，切到串口视图直接就能用，不用断开重连。未连接时，顶部有「去『调参』连接」按钮。串口视图开着时轮询会停掉，两个窗格里只有你手敲的收发；切回调参后轮询自动恢复。

## 接入项目

在 `adapters/` 下新增一个 `.mjs` 文件，把导出的适配器登记到 [适配器入口](adapters/index.mjs)。下例假定设备收到 `READ` 后回复 `PID 目标值 实测值`，写入速度后回复 `OK SPEED 实际值`。

```js
export const motor = {
  label: "电机调试",
  transports: { serial: { baudRate: 115200 } },
  channels: { speed: { label: "转速环", unit: "rpm" } },
  modules: {
    speedCommand: {
      type: "slider", label: "转速指令", max: 300, unit: "rpm", span: 1,
      run: (api, value) => api.ask("SPEED " + value, (line) => {
        if (line.startsWith("ERR ")) throw new Error(line);
        const match = /^OK SPEED (\d+)$/.exec(line);
        if (match) return Number(match[1]);
      }),
    },
    speedPlot: { type: "curve", channel: "speed" },
    actual: { type: "bar", label: "实测转速", source: { channel: "speed", series: "actual" }, max: 300, unit: "rpm" },
  },
  panels: [
    { label: "转速调试", columns: 2, modules: ["speedCommand", "actual", "speedPlot"] },
    { label: "运行监控", modules: ["actual"] },
  ],
  sample: ({ ask }) => ask("READ", (line) => {
    if (!line.startsWith("PID ")) return;
    const [target, actual] = line.slice(4).trim().split(/\s+/).map(Number);
    return { points: { speed: { target, actual } } };
  }),
};
```

### 面板与联动

最简注册只需一个带 `label` 和 `modules` 的面板，模块用 ID 和 `type` 声明。面板和模块按登记顺序排布，关联模块可以放在一起。

组件可直接写在面板的 `modules` 对象里，也可先在适配器顶层的 `modules` 登记，再按 ID 引用。同一组件可以挂在多个面板。面板的 `modules` 对象可同时包含内联定义和组件 ID，引用组件时默认使用登记 ID 作为状态键或采样通道名。

| 配置 | 布局 |
| --- | --- |
| 面板的 `position` | `main` 为主区，也是默认位置。可用 `sidebar` 放入侧栏，`footer` 放在主区面板下方，或 `topbar` 固定到顶栏。顶栏面板不显示标题和卡片，只适合急停这类常驻动作。 |
| 面板的 `description` | 显示在标签页标题下方的一句说明，标签页模式下不会隐藏。 |
| 项目的 `panelMode` | 主区有多个面板时默认使用标签页。设为 `"stack"` 可依次展开。 |
| 面板的 `columns`、`mobileColumns` | `columns` 设置桌面列数，默认一列。`mobileColumns` 设置窄屏列数，主区和底部默认一列，侧栏默认沿用桌面列数。 |
| 模块的 `span`、`wide` | `span` 指定占几列，`wide: true` 占整行。曲线、表格、状态和原始报文默认占整行。 |

曲线用 `type: "curve"`，通过 `channel` 指定通道，省略时使用与组件同名的通道。可设 `unit`、`windowMs`（默认 10000）和 `gapMs`。默认画出通道的全部序列，包含 `target` 和 `actual` 时显示误差。曲线也可用 `series` 指定其中一部分序列，并调整 `label`、`color` 和 `stepped`。

图表用 `value`（数值卡）、`bar`（条形图，可设 `min`、`max`）或 `table`（`rows` 中每行填 `label`、`source`、可选 `unit`）。`status` 显示设备状态，`console` 显示原始报文，可用 `open: true` 默认展开。`note` 是静态说明，写 `text`，用来在控件旁边解释"这一步会发生什么"。

`stack` 用 `type: "stack"`、`modules` 和可选 `columns`（默认 1）把若干模块竖着叠成一栏，栏内 `columns: 3` 可让三个读数并排。加 `card: true` 会把整栏合成一张面板，子项之间用分隔线隔开；`label` 给这张卡加标题；`fill: true` 让它和同排的地图等高，内部各行均匀铺开。外层面板按需要设 `columns`，再用模块的 `span` 跨栏；例如 `columns: 3` 时左栏卡占 1 栏、地图占 2 栏，地图（`span: 2, wide: false`）就能尽量放大。窄屏时 stack 自动收成一列。

使用 `bind` 指定控件的共享状态键，省略时采用控件 ID。返回设备确认的数字、布尔值或 `{ value, message }`，控件会回显实际值。也可以用 `api.publish` 发布确认值，或通过 `status`、`onFrame` 的 `values` 更新。等待设备确认时，控件保留最近一次确认值并显示「待确认」。控件可用 `enabledWhen(values)` 声明启用条件。

图表通过 `source: "状态键"` 读取共享状态，或通过 `source: { channel: "通道 ID", series: "序列 ID" }` 读取采样值。后者随时间轴同步回看。

### 采样通道

在适配器顶层用 `channels` 登记通道。每项可设置用于显示和导出的 `label`、`unit`，默认序列为 `target`、`actual`。也可用 `series: { value: { label: "名称" } }` 登记单值通道。采样消息的 `points` 按通道 ID 提供数据。

曲线、图表和坐标图可以引用同一个通道，也可把它们放到不同面板。采集和 CSV 导出由通道决定，面板中只放读数或坐标点时也可以回看。

### 图片、SVG 和二维坐标图

在面板的 `modules` 下登记所需组件。

```js
trackImage: {
  type: "image", label: "赛道参考图", span: 1,
  src: new URL("./assets/balance/track.png", import.meta.url),
  alt: "标有两个交会点的赛道俯视图",
  style: { width: "90%", height: 320, align: "center", fit: "contain" },
},
axes: {
  type: "svg", alt: "坐标方向示意",
  markup: '<svg viewBox="0 0 80 60"><path d="M15 10V45H70 M10 15L15 10L20 15 M65 40L70 45L65 50" fill="none" stroke="black" stroke-width="2"/></svg>',
  style: { width: 120, height: 90, align: "center", color: "var(--accent)" },
},
map: {
  type: "xy", label: "路径", equalScale: true,
  style: { height: 320, color: "var(--accent)", gridColor: "var(--line)" },
  x: { label: "X（m）", min: -1, max: 3 },
  y: { label: "Y（m）", min: -1, max: 2 },
  points: [{ id: "start", label: "起点", x: 0, y: 0, radius: 6 }],
  lines: [{
    id: "main", label: "主线", points: [[0, 0], [1, 1], [2, 1]], strokeWidth: 3,
    run(api, { id, x, y }) {
      api.publish({ selectedRoute: id, selectedX: x, selectedY: y });
    },
  }],
},
```

- `image` 用 `src` 加载图片。SVG 用 `type: "svg"`，可传文件的 `src` 或完整的 `markup`。项目素材可放入 `adapters/assets/`，在适配器中用 `new URL(..., import.meta.url)` 引用。SVG 以矢量图片显示。
- 三种组件均可通过 `style` 设置显示区的 `width`、`height`、`align`（`left`、`center`、`right`）和 `background`。数字宽高使用像素，也可填写 CSS 长度，宽度还支持百分比。面板的 `columns`、模块登记顺序和 `span` 控制模块排布。
- 图片和 SVG 还可以设置 `fit`（`contain` 或 `cover`）和 CSS `filter`。项目内 SVG 和内嵌 SVG 可以用 `color` 统一着色，也可直接在 SVG 源中指定各部分的颜色。
- 二维坐标图在省略轴范围时按数据自动定范围，`equalScale: true` 让两轴采用相同的单位长度。点的 `x` 和 `y` 可以是数值、共享状态键或 `{ channel, series }`。两轴可引用不同通道，点会跟随时间轴回看。
- 坐标图的 `gridColor`、`axisColor` 和 `selectionColor` 设在 `style` 中。点和线可单独设 `color` 和 `strokeWidth`，点还可设 `radius`。坐标图的 `hint` 设置底部提示语，例如"点击中心线设定起点"。
- 点击点或线会高亮并显示坐标，也可用 Tab 聚焦后按 Enter 或空格选中。点返回自身坐标，点击线返回线上离点击处最近的坐标。用键盘选线时返回首点。需要联动或发送命令时，给对应点或线注册 `run(api, { id, kind, label, x, y })`，线还会提供 `points`。带回调的图元在连接后可按队列执行，可用 `enabledWhen(values)` 控制启用条件。

### 控件类型

| 类型 | 回调参数和交互 |
| --- | --- |
| `button` | 普通按钮，默认类型。点击调用 `run(api)`。 |
| `normally-open` | 常开触点。按下传入 `true`（闭合），松开传入 `false`（断开）。 |
| `normally-closed` | 常闭触点。按下传入 `false`（断开），松开传入 `true`（闭合）。 |
| `momentary` | 点动按键。按下传入 `true`，松开传入 `false`。 |
| `toggle` | 交替按键。每次点击传入当前确认状态的反值，回执确认后更新状态。可用 `initial` 设置初始显示。 |
| `slider` | 通过 `orientation: "horizontal"` 或 `"vertical"` 设置方向。可设 `min`、`max`、`step`、`initial` 和 `unit`。拖动时预览数值，松开时提交，也可用键盘调节。 |

按下和松开串行发送。指针取消、失去焦点或页面隐藏时，按住的按钮会发出松开事件。普通按钮可设 `stop`，它的回调接管停机，正在按住的控件和排队的动作随之取消。可设 `motion` 标记动作可能启动设备，或设 `record` 在动作成功后开启采集（布尔值或接收动作结果的函数）。

按钮有四种样式：默认描边、`variant: "primary"` 实心强调、`variant: "ghost"` 文字按钮，以及 `stop` 的危险配色。四种都有悬停和按下反馈，按下时压暗一档并下沉 1px。`variant: "critical"` 是实心危险按钮，用于顶栏急停；禁用时仍保留红色身份，不会和普通按钮混在一起。

`toggle` 可以用 `labelOf(value)` 根据当前值改文字（例如「发车／停车」），用 `stopWhen(value)` 在行驶时套用危险色，用 `primaryWhen(value)` 在停止时套用实心主按钮。`title` 可给按钮加悬停说明。

### 接收数据和调用设备

| 注册项 | 用途 |
| --- | --- |
| `chartMode` | 面板默认同时展示其中的所有曲线。设为 `"select"` 时默认显示各面板的第一条曲线，也可从下拉框切回全部。 |
| `sample(api)` | 采集时轮询并返回 `{ tick, points }`，可设 `intervalMs`（默认 50）。返回 `undefined` 可跳过当前样本，返回 `null` 则停止本轮的采样轮询。 |
| `onFrame(frame, memory)` | 处理设备主动上报。同步返回 `{ sample, status, values }`，按需提供字段。未识别的帧返回 `undefined`。 |
| `status(api)` | 连接时查询状态。采集期间按 `statusIntervalMs`（默认 500）刷新。返回 `{ rows, running, values }`，其中 `rows` 是 `[名称, 值]` 列表，`values` 是共享状态的键值映射。可用 `running` 标记设备运行中，界面会禁用断开按钮。 |
| `guidance(values)` | 返回主区顶部那句"现在该做什么"。按 `values` 里的连接状态、平衡/运行状态给下一步提示；未连接时的通用引导由界面提供。 |
| `transports` | `ble` 填 `service`、`write`、`notify`，可选 `filters` 和 `chunkSize`。`serial` 填 `baudRate` 等串口选项。其他连接方式注册 `{ label, open({ receive, lost }) }`，返回 `{ name, write(bytes), close() }`。收到字节调用 `receive(bytes)`，意外断开调用 `lost(原因)`。 |
| `codec` | 默认按 UTF-8 文本行收发。自定义 `encode(payload)` 生成字节，`decoder(emit)` 返回分包处理函数，拼出完整帧后调用 `emit(frame)`。可用 `format(value)` 定义日志文本。 |
| `command` | 注册 `command(api, text)` 可在原始报文模块中输入命令。采集始终记录收发报文。 |
| `files` | 配置文件名与路径的映射。自带服务按项目根目录解析路径，适配器通过 `api.sources()` 读取文本。修改映射后重启本地服务。 |

`points` 以通道 ID 为键，每项包含已注册序列的数值。某个通道在该帧无有效样本时可省略。样本和通道数据均可提供 `tick`，为 32 位无符号毫秒数，分别表示回执与控制时刻。省略时使用浏览器时钟或该样本的回执时刻。CSV 每帧按通道写一行，附带有效位。自定义序列按 ID 增加列。

`api.ask(command, parse, timeoutMs)` 发送并等待匹配帧。传 `null` 可单独等帧。解析函数返回 `undefined` 时继续等待，返回其他值时结束。`api.send(command)` 直接发送，`api.progress(text)` 更新提示，`api.log(text)` 记录事件，`api.memory` 在同一次连接内共享。通过 `api.values` 读取当前共享状态，用 `api.publish({ 键: 值 })` 从回调更新多个状态。

原有适配器仍可使用顶层 `charts` 和 `actions`，或用 `panels.curves`、`panels.charts`、`panels.controls` 注册。省略顶层 `channels` 时，旧曲线按组件 ID 自动登记同名通道，`{ curve, series }` 也可作为同名通道的引用。

## 界面主题

右上角可以切换浅色和深色主题。首次打开时跟随系统设置，手动选择会保存在浏览器中。组件表面、文字和图表默认配色随主题切换。适配器可用 `var(--accent)`、`var(--surface)` 和 `var(--line)` 等颜色来适配两个主题。

## 嵌入其他网页

引入 `lib/style.css`，从 `lib/visualizer.mjs` 导入 `mountPidVisualizer`。传入页面容器和适配器映射即可挂载。可选参数 `readSources(id, signal)` 提供配置文本，`saveLogs({ log, csv }, signal)` 保存日志并返回下载链接 `{ log, csv }`。省略 `saveLogs` 时，页面生成浏览器下载链接。挂载函数返回异步卸载函数，卸载时返回当前记录的日志内容。

## 分发

仓库自带 `runtime\node.exe`（约 86 MB），`start.cmd` 优先使用它。把整个目录复制给同学，双击 `start.cmd` 就能用，不用安装 Node，也不用联网。浏览器同样要求桌面版 Edge 或 Chrome。

适配器的 `files` 映射指向本仓库的 `App/param.c` 与 `App/line_track.c`（`../../App/...`）。只复制 `tools\BluetoothConsole` 时其余功能照常，点「下发配置」会提示找不到源文件。
