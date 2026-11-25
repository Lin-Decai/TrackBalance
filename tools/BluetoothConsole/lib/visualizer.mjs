import { connectDevice } from "./transport.mjs";
import { Capture, channelFor, chartFor, drawPlot, formatValue, frameIndexAt } from "./telemetry.mjs";
import {
  alarmView, consoleView, controlView, dataView, definition, diagnosticsView, noteView, panelsFor,
  parameterView, statusView,
} from "./modules.mjs";
import { imageView, xyView } from "./graphics.mjs";

const dashboard = `
  <header class="topbar">
    <div class="devicebar">
      <h1 class="brand">
        <span class="brand-mark" aria-hidden="true">
          <svg viewBox="0 0 24 24" focusable="false">
            <path d="M5 10.5h14a2 2 0 0 1 2 2V15H3v-2.5a2 2 0 0 1 2-2Z" fill="currentColor"/>
            <circle cx="7.5" cy="18" r="2.3" fill="currentColor"/>
            <circle cx="16.5" cy="18" r="2.3" fill="currentColor"/>
            <path d="M11 3.2h2v7.3h-2z" fill="currentColor"/>
            <path d="M9.4 2.6h5.2v1.7H9.4z" fill="currentColor"/>
          </svg>
        </span>
        <span>BalanceCar 控制台</span>
      </h1>
      <div class="view-switch" role="group" aria-label="页面">
        <button type="button" data-view="tune" aria-pressed="true">调参</button>
        <button type="button" data-view="serial" aria-pressed="false">串口</button>
      </div>
      <form class="setup device-setup" data-ui="setup">
        <label data-field="adapter">项目适配器<select data-ui="adapter"></select></label>
        <label>连接方式<select data-ui="transport"></select></label>
        <fieldset data-ui="transport-fields" hidden></fieldset>
        <button type="submit" class="primary" data-ui="connect"></button>
        <p class="help device-notice" data-ui="notice" role="status"></p>
      </form>
      <div class="connection-indicator" data-ui="connection" role="status"></div>
      <div class="device-tools">
        <button type="button" data-ui="diagnose" hidden>诊断</button>
        <div class="topbar-slot" data-ui="device-actions"></div>
        <div class="theme-switch" role="group" aria-label="界面主题">
          <button type="button" data-theme-choice="light" aria-pressed="false">浅色</button>
          <button type="button" data-theme-choice="dark" aria-pressed="false">深色</button>
        </div>
      </div>
    </div>
    <div class="modebar">
      <div class="mode-select">
        <div class="segmented" data-ui="primary-modes" role="group" aria-label="运行模式"></div>
        <div class="segmented" data-ui="track-modes" role="group" aria-label="循迹来源" hidden></div>
      </div>
      <div class="mode-actions">
        <span class="run-chip" data-ui="run-chip"></span>
        <div class="topbar-slot" data-ui="mode-actions"></div>
        <div class="segmented" data-ui="mode-views" role="group" aria-label="视图" hidden>
          <button type="button" data-mode-view="live" aria-pressed="true">实时</button>
          <button type="button" data-mode-view="params" aria-pressed="false">参数</button>
        </div>
        <span class="capture-status" data-ui="capture-status" aria-live="polite"></span>
        <div class="log-links" data-ui="log-links"></div>
        <button type="button" class="capture" data-ui="capture">开始采集</button>
      </div>
    </div>
  </header>
  <main class="workspace" data-ui="workspace">
    <p class="guidance" data-ui="guide" role="status"></p>
    <div class="landing" data-ui="landing">
      <h2></h2>
      <div class="landing-actions" data-ui="landing-actions"></div>
      <p class="help" data-ui="landing-help"></p>
    </div>
    <div class="workspace-body" data-ui="workspace-body">
      <div class="workspace-main">
        <div class="registered-panels" data-ui="main-panels"></div>
      </div>
    </div>
    <div class="timeline-bar chart-controls" data-ui="chart-controls" hidden>
      <div class="time-controls">
        <div class="timeline">
          <div class="timeline-label"><span>回看时间</span><output data-ui="time-readout"></output></div>
          <input type="range" data-ui="time-slider" min="0" max="0" step="1" value="0" aria-label="回看时间">
        </div>
        <button type="button" data-ui="follow">暂停画面</button>
      </div>
    </div>
  </main>
  <section class="terminal" data-ui="terminal" hidden></section>`;

const addressFields = `
  <label>设备地址<input name="host" placeholder="IP 或主机名" required></label>
  <label>设备端口<input name="port" type="number" min="1" max="65535" required></label>`;
const builtInTransports = new Map([
  ["serial", {
    label: "串口（USB / COM / 蓝牙 SPP）",
    fields: '<label>波特率<input name="baudRate" type="number" min="1" value="115200" required></label>',
  }],
  ["ble", {
    label: "低功耗蓝牙（BLE）",
    fields: `
      <details>
        <summary>高级设置</summary>
        <label>服务 UUID<input name="service"></label>
        <label>写入特征 UUID<input name="write"></label>
        <label>通知特征 UUID<input name="notify"></label>
      </details>`,
  }],
  ["tcp", { label: "TCP", fields: addressFields }],
  ["udp", {
    label: "UDP",
    fields: addressFields + '<label>本地端口（可选）<input name="localPort" type="number" min="0" max="65535"></label>',
  }],
  ["websocket", {
    label: "WebSocket",
    fields: '<label>WebSocket 地址<input name="url" placeholder="ws://设备地址:端口" required></label>',
  }],
]);
const clock = () => new Date().toLocaleTimeString("zh-CN", { hour12: false });
const chartLabel = ({ label, unit }) => unit ? label + "（" + unit + "）" : label;
const dataTypes = new Set(["value", "bar", "table"]);
const themeKey = "pid-visualizer.theme";
const isConfirmedValue = (value) => typeof value === "string" || typeof value === "boolean" || Number.isFinite(value);
const sourceChannel = (source) => source?.channel ?? source?.curve;

function chartView(document, chart) {
  const node = document.createElement("article");
  node.className = "curve-module";
  node.innerHTML = `
    <div class="plot-toolbar">
      <div class="plot-heading"><h3></h3><span class="window"></span></div>
      <dl class="readings"></dl>
    </div>
    <div class="plot"><canvas></canvas><span class="plot-message"></span></div>`;
  node.querySelector("h3").textContent = chartLabel(chart);
  node.querySelector(".window").textContent = chart.windowMs / 1000 + " 秒窗口";
  const readings = node.querySelector(".readings");
  const values = new Map();
  for (const [index, { key, label, color, stepped }] of chart.series.entries()) {
    const property = "--pid-series-" + index;
    node.style.setProperty(property, color);
    const cell = definition(document, label, "—");
    const swatch = document.createElement("i");
    swatch.style.borderColor = "var(" + property + ")";
    swatch.classList.toggle("stepped", stepped);
    swatch.setAttribute("aria-hidden", "true");
    cell.firstElementChild.prepend(swatch);
    cell.lastChild.style.color = "var(" + property + ")";
    values.set(key, cell.lastChild);
    readings.append(cell);
  }
  let error;
  if (chart.showError) {
    const cell = definition(document, "误差", "—");
    error = cell.lastChild;
    readings.append(cell);
  }
  const canvas = node.querySelector("canvas");
  canvas.setAttribute("aria-label", chartLabel(chart) + "曲线");
  return { node, canvas, values, error, message: node.querySelector(".plot-message") };
}

export function mountDeviceConsole(root, adapters, {
  readSources, saveLogs, openNetwork, onFrame, onLink, paused,
} = {}) {
  const entries = Object.entries(adapters);
  if (!entries.length) throw new Error("请至少注册一个项目适配器。");
  const document = root.ownerDocument;
  const view = document.defaultView;
  const lifetime = new AbortController();
  root.classList.add("pid-visualizer");
  root.innerHTML = dashboard;
  const ui = Object.fromEntries([...root.querySelectorAll("[data-ui]")].map((node) => [node.dataset.ui, node]));
  const themeButtons = [...root.querySelectorAll("[data-theme-choice]")];
  const systemTheme = view.matchMedia("(prefers-color-scheme: dark)");
  let themeChoice;
  try {
    const saved = view.localStorage.getItem(themeKey);
    if (saved === "light" || saved === "dark") themeChoice = saved;
  } catch { /* 浏览器禁用存储时仍可切换主题。 */ }
  const option = (select, value, label) => select.add(new view.Option(label, value));
  const transports = new Map();
  const transportFields = ui["transport-fields"];
  const messages = [];
  const downloads = [];
  let selected;
  let activeGroup = null;      // null | "pid" | "track" | "device"
  let activeTrack = null;      // tracking 子模式配置
  let activeView = "live";     // "live" | "params"
  let lastGroup = "track";
  let modePending = null;
  let liveLink = null;
  let connected;
  let lastStats;
  let history;
  let review;
  let captureState = "idle";
  let sampleMessage = "";
  let plotFrame = 0;
  const channels = [];
  const channelIndices = new Map();
  const panels = [];
  const controls = [];
  const statuses = [];
  const consoles = [];
  const alarms = [];
  const diagnostics = [];
  const parameterPanels = [];
  /* local 按键的值：不发给设备，也就不存在会话里，断开重连后保持。 */
  const localValues = new Map();
  const observer = new view.ResizeObserver(renderPlots);

  function updateTheme() {
    const theme = themeChoice ?? (systemTheme.matches ? "dark" : "light");
    root.dataset.pidTheme = theme;
    for (const button of themeButtons) {
      button.setAttribute("aria-pressed", String(button.dataset.themeChoice === theme));
    }
    renderPlots();
  }

  function notice(text, error = false) {
    ui.notice.textContent = text;
    ui.notice.dataset.error = error;
  }

  function captureNotice(text, error = false) {
    ui["capture-status"].textContent = text;
    ui["capture-status"].dataset.error = error;
  }

  const workspaceKey = () => {
    if (!selected?.workspaces) return "main";
    if (activeGroup === "device") return "device";
    if (activeGroup === "pid") return "pid";
    return activeTrack?.workspace ?? null;
  };
  const modeActive = () => Boolean(selected?.workspaces) &&
    (activeGroup === "pid" || (activeGroup === "track" && Boolean(activeTrack)));
  const needLanding = () => Boolean(selected?.workspaces) &&
    (activeGroup === null || (activeGroup === "track" && !activeTrack));

  function renderModes() {
    const config = selected.workspaces;
    ui["primary-modes"].replaceChildren();
    ui["track-modes"].replaceChildren();
    for (const mode of config?.primary ?? []) {
      const button = document.createElement("button");
      button.type = "button";
      button.dataset.mode = mode.id;
      button.dataset.hint = mode.hint ?? "";
      button.textContent = mode.label;
      if (mode.hint) button.title = mode.hint;
      button.addEventListener("click", () => switchGroup(mode.id));
      ui["primary-modes"].append(button);
    }
    for (const track of config?.tracking ?? []) {
      const button = document.createElement("button");
      button.type = "button";
      button.dataset.mode = track.id;
      button.dataset.hint = track.hint ?? "";
      button.textContent = track.label;
      if (track.hint) button.title = track.hint;
      button.addEventListener("click", () => switchTrack(track));
      ui["track-modes"].append(button);
    }
    ui["primary-modes"].hidden = !(config?.primary?.length);
    ui.diagnose.hidden = !config?.device;
    ui.diagnose.textContent = config?.device?.label ?? "诊断";
    ui.diagnose.setAttribute("aria-pressed", "false");
  }

  function renderLanding() {
    if (!needLanding()) {
      ui.landing.hidden = true;
      return;
    }
    const tracking = activeGroup === "track";
    ui.landing.hidden = false;
    ui.landing.querySelector("h2").textContent = tracking ? "选择循迹来源" : "选择运行模式";
    ui["landing-help"].textContent = tracking
      ? "光电只看光电；地图/混合才会出现赛道图。选好后进入实时页并自动开始采集。"
      : "先选模式；进入实时页会自动开始采集，停止采集后保存。";
    const actions = ui["landing-actions"];
    actions.replaceChildren();
    const items = tracking ? selected.workspaces?.tracking ?? [] : selected.workspaces?.primary ?? [];
    for (const item of items) {
      const button = document.createElement("button");
      button.type = "button";
      button.className = tracking ? "" : "primary";
      button.textContent = item.label;
      button.addEventListener("click", () => {
        if (tracking) switchTrack(item);
        else switchGroup(item.id);
      });
      actions.append(button);
    }
  }

  function applyWorkspace() {
    const key = workspaceKey();
    root.dataset.workspace = key ?? "none";
    root.dataset.workspaceMode = selected.workspaces ? "states" : "legacy";
    root.dataset.modeView = activeView;
    const config = selected.workspaces;
    for (const button of ui["primary-modes"].children) {
      button.setAttribute("aria-pressed", String(button.dataset.mode === activeGroup));
    }
    for (const button of ui["track-modes"].children) {
      button.setAttribute("aria-pressed",
        String(activeGroup === "track" && button.dataset.mode === activeTrack?.id));
    }
    ui["track-modes"].hidden = activeGroup !== "track" || !(config?.tracking?.length);
    ui.diagnose.setAttribute("aria-pressed", String(activeGroup === "device"));
    const showViews = modeActive() && activeGroup !== "device";
    ui["mode-views"].hidden = !showViews;
    for (const button of ui["mode-views"].querySelectorAll("[data-mode-view]")) {
      button.setAttribute("aria-pressed", String(button.dataset.modeView === activeView));
    }
    renderLanding();
    const landing = needLanding();
    ui["workspace-body"].hidden = landing;
    for (const panel of panels) {
      let visible;
      if (panel.position === "topbar") {
        visible = (panel.workspaces ?? ["*"]).some((scope) =>
          scope === "*" || scope === key || (scope === "track" && activeGroup === "track"));
        if (panel.name === "发车") visible = visible && activeView === "live";
      } else {
        visible = !landing && (panel.workspace === undefined ||
          (panel.workspace === key && (panel.view ?? "live") === activeView));
      }
      if (!visible && !panel.node.hidden) {
        for (const { release } of panel.controls) release?.();
      }
      panel.node.hidden = !visible;
    }
    const captureAllowed = modeActive() && activeView === "live";
    ui.capture.hidden = !captureAllowed && captureState !== "recording";
    updateTimeline();
    updateControls();
  }

  function requestMode(track) {
    const session = connected;
    if (!session?.ready || track?.mode === undefined) return;
    const token = {};
    const action = {
      label: "切换循迹来源",
      run: async (api) => {
        try {
          return await selected.setTrackMode(api, track.mode);
        } finally {
          if (modePending === token) modePending = null;
        }
      },
    };
    modePending = token;
    const job = session.job;
    if (job?.kind === "status" || job?.kind === "sample") job.controller.abort();
    session.queue.push({ action, value: undefined, release: false });
    runQueuedControl(session);
  }

  /* 进入实时页就自动开始记录：地图摆位、TRACK/MPOS、发车和整段运行都在同一份日志里。
   * 已经录着时不重置，切换模式/参数页也不会断，直到用户点「停止采集」。 */
  /* 2026-11-24：不再"进页面就自动采集"。
   * 原行为会在点模式/视图按钮时就开录像，导致日志开头混入大量未发车数据。
   * 现在只保留手动「开始采集」，采集起点由使用者决定（发车前点一次）。 */
  function autoCapture() {
    return;
  }

  function switchGroup(group) {
    if (!selected.workspaces) return;
    if (connected?.ready && connected.values.runOn) {
      notice("先停车再切换运行模式。", true);
      return;
    }
    if (group === activeGroup && !(group === "track")) return;
    activeGroup = group;
    activeTrack = null;
    activeView = "live";
    lastGroup = group === "device" ? lastGroup : group;
    applyWorkspace();
    autoCapture();
  }

  function switchTrack(track) {
    if (!track) return;
    if (connected?.ready && connected.values.runOn) {
      notice("先停车再切换循迹来源。", true);
      return;
    }
    const same = activeGroup === "track" && activeTrack?.id === track.id && activeView === "live";
    activeGroup = "track";
    activeTrack = track;
    activeView = "live";
    lastGroup = "track";
    applyWorkspace();
    autoCapture();
    if (connected?.ready && track.mode !== undefined &&
        Number(connected.values.mapMode) !== track.mode) {
      requestMode(track);
    } else if (!same && !connected) {
      /* 离线选择会在下次连接后补发 MODE。 */
      modePending = null;
    }
  }

  function switchDevice() {
    if (!selected.workspaces?.device) return;
    if (activeGroup === "device") {
      activeGroup = lastGroup;
    } else {
      lastGroup = activeGroup ?? "track";
      activeGroup = "device";
    }
    activeView = "live";
    applyWorkspace();
    autoCapture();
  }

  function switchView(next) {
    if (!modeActive() || activeGroup === "device") return;
    if (next !== "live" && next !== "params") return;
    activeView = next;
    applyWorkspace();
    autoCapture();
  }

  function updateGuidance() {
    const session = connected;
    let text;
    if (!session?.ready) {
      text = "";   /* 未连接提示已去掉：顶栏连接区本身已经说明了状态 */
    } else if (selected.workspaces && activeGroup === null) {
      text = "先选择运行模式：PID 三环调参，或循迹调参。";
    } else if (selected.workspaces && activeGroup === "track" && !activeTrack) {
      text = "选择循迹来源：光电 / 地图 / 混合。";
    } else {
      text = selected.guidance?.(session.values, {
        group: activeGroup, track: activeTrack?.id, workspace: workspaceKey(),
        tracking: activeGroup === "track", view: activeView, capture: captureState,
      }) ?? "已连接设备。";
      const hasCurves = panels.some(({ node, usesTimeline }) => !node.hidden && usesTimeline);
      if (activeView === "live" && captureState !== "recording" && hasCurves) {
        text += " 点「开始采集」后曲线才更新。";
      }
    }
    ui.guide.textContent = text;
    ui.guide.dataset.online = String(Boolean(session?.ready));
  }

  function enabledByAdapter(session, action) {
    return !action.enabledWhen || Boolean(action.enabledWhen(session.values));
  }

  function canRun(session, action) {
    if (!session?.ready || !enabledByAdapter(session, action)) return false;
    const kind = session.job?.kind;
    if (action.stop) return kind !== "stop" && !session.queue.some(({ action }) => action.stop);
    if (session.pendingConfiguration.size && !action.readback) return false;
    const held = action.key !== undefined && Array.from(session.held.keys()).some((item) => item.key === action.key);
    return !session.queue.length && !held && kind !== "control" && kind !== "stop";
  }

  function updateControls() {
    const ready = Boolean(connected?.ready);
    if (!connected) modePending = null;
    const job = connected?.job?.kind;
    const busy = job === "control" || job === "stop";
    const queued = connected?.queue.length;
    const pendingConfiguration = Boolean(connected?.pendingConfiguration.size);
    ui.adapter.disabled = Boolean(connected) || captureState !== "idle";
    ui.transport.disabled = Boolean(connected);
    transportFields.disabled = Boolean(connected);
    const kind = ui.transport.value;
    const connectLabel = kind === "ble" ? "扫描并连接" : kind === "serial" ? "选择并连接串口" : "连接设备";
    ui.connect.textContent = connected ? (ready ? "断开连接" : connected.closing ? "正在断开…" : "连接中…") : connectLabel;
    ui.connect.disabled = connected ? !ready || connected.mayRun || busy ||
      Boolean(queued || connected.held.size) : !kind;
    ui.connection.textContent = ready ? "已连接 · " + connected.wire.name : connected ?
      ui.connect.textContent : "未连接";
    ui.connection.dataset.online = ready;
    const wire = ready ? connected.wire : null;
    if (wire !== liveLink) {
      liveLink = wire;
      onLink?.(wire ? { name: wire.name, send: (text) => wire.send(text) } : null);
    }
    const runOn = Boolean(connected?.values.runOn);
    const modeButtons = [...ui["primary-modes"].children, ...ui["track-modes"].children];
    for (const button of modeButtons) {
      button.disabled = ready && runOn;
      button.title = button.disabled ? "先停车再切换模式" : (button.dataset.hint ?? "");
    }
    ui.diagnose.disabled = ready && runOn;
    ui.diagnose.title = ui.diagnose.disabled ? "先停车再进入诊断" : "";
    for (const button of ui["mode-views"].querySelectorAll("[data-mode-view]")) {
      button.disabled = ready && runOn && button.dataset.modeView === "params";
      button.title = button.disabled ? "行驶中不能改参数，先停车" : "";
    }
    ui["run-chip"].textContent = ready ?
      (connected.values.balanceOn ? "平衡 开" : "平衡 关") + " · " +
      (runOn ? "运行 中" : "已停车") : "";
    ui["run-chip"].dataset.run = String(runOn);
    for (const panel of panels) {
      if (panel.position === "topbar" && panel.name === "发车") {
        panel.node.hidden = !(activeGroup === "track" && activeTrack && activeView === "live") && !runOn;
      }
    }
    ui.capture.textContent = ({ idle: "开始采集", recording: "停止采集", saving: "正在保存…", unsaved: "重试保存" })[captureState];
    ui.capture.disabled = captureState === "saving" ||
      (captureState === "idle" && (!ready || pendingConfiguration));
    ui.capture.hidden = !(modeActive() && activeView === "live") && captureState !== "recording";
    ui.capture.dataset.recording = String(captureState === "recording");
    ui["capture-status"].hidden = (!ready && captureState === "idle") ||
      (!modeActive() && captureState !== "recording");
    for (const { enable } of consoles) enable(ready && !busy && !queued && !pendingConfiguration, {
      serial: kind === "serial",
      command: Boolean(selected.command),
    });
    for (const alarm of alarms) alarm.enable(ready && !busy && !queued && !pendingConfiguration);
    const stats = connected?.stats ?? lastStats;
    for (const diagnostic of diagnostics) diagnostic.update(stats);
    for (const { readAction, writeAction, update } of parameterPanels) {
      update({
        values: connected?.values, unconfirmed: connected?.unconfirmed, ready,
        canRead: canRun(connected, readAction), canWrite: canRun(connected, writeAction),
      });
    }
    for (const { action, update } of controls) {
      if (action.local) {
        update(localValues.get(action.key), true);
        continue;
      }
      update(connected?.values[action.key], canRun(connected, action), connected?.held.has(action),
        connected?.unconfirmed.has(action.key));
    }
    if (panels.some(({ node, data }) => !node.hidden && data.length)) renderPlots();
    updateGuidance();
  }

  function clearDownloads() {
    for (const url of downloads.splice(0)) view.URL.revokeObjectURL(url);
    ui["log-links"].replaceChildren();
  }

  function selectAdapter() {
    selected = adapters[ui.adapter.value];
    lastStats = undefined;
    history = undefined;
    review = undefined;
    sampleMessage = "";
    messages.length = 0;
    clearDownloads();
    captureNotice("未连接设备。");
    const presets = new Map(Object.entries(selected.transports ?? {}));
    const kinds = new Set([...presets.keys(), ...builtInTransports.keys()]);
    const template = document.createElement("template");
    transports.clear();
    ui.transport.replaceChildren();
    for (const kind of kinds) {
      const preset = presets.get(kind) ?? {};
      const builtIn = builtInTransports.get(kind);
      option(ui.transport, kind, preset.label ?? builtIn?.label ?? kind);
      template.innerHTML = preset.open ? "" : (builtIn?.fields ?? "");
      for (const field of template.content.querySelectorAll("input")) {
        field.defaultValue = preset[field.name] ?? field.defaultValue;
        field.spellcheck = false;
        if (field.type === "text" && field.required) field.pattern = ".*\\S.*";
      }
      transports.set(kind, { preset, fields: [...template.content.children] });
    }
    activeGroup = selected.workspaces ? null : "legacy";
    activeTrack = null;
    activeView = "live";
    lastGroup = "track";
    modePending = null;
    const adapterField = ui.adapter.closest("label");
    if (adapterField) adapterField.hidden = entries.length < 2;
    renderModes();
    mountPanels();
    applyWorkspace();
    selectTransport();
  }

  function selectTransport() {
    const { fields } = transports.get(ui.transport.value);
    transportFields.replaceChildren(...fields);
    transportFields.hidden = fields.length === 0;
    notice("");
    updateControls();
  }

  function mountPanels() {
    observer.disconnect();
    channels.length = panels.length = controls.length = statuses.length = consoles.length = 0;
    alarms.length = diagnostics.length = parameterPanels.length = 0;
    channelIndices.clear();
    for (const [id, spec] of Object.entries(selected.channels ?? {})) registerChannel(id, spec);
    const targets = {
      topbarDevice: ui["device-actions"], topbarMode: ui["mode-actions"],
      workspace: ui["main-panels"],
    };
    for (const target of Object.values(targets)) target.replaceChildren();

    for (const { label, position = "workspace", workspace, view, workspaces, slot, rows,
      columns = 1, mobileColumns = 1, modules } of panelsFor(selected)) {
      const entries = Object.entries(modules ?? {});
      if (!entries.length) continue;
      if (!["topbar", "workspace", "main", "sidebar", "footer"].includes(position) ||
          [columns, mobileColumns].some((count) => !Number.isInteger(count) || count < 1)) {
        throw new Error("面板 " + (label ?? "") + " 的位置或列数无效。");
      }
      const name = label ?? "面板 " + (panels.length + 1);
      const grid = document.createElement("div");
      grid.className = "module-grid";
      grid.style.setProperty("--columns", columns);
      grid.style.setProperty("--mobile-columns", mobileColumns);
      if (typeof rows === "string" && rows.trim()) grid.style.gridTemplateRows = rows;
      const panel = {
        node: null, heading: null, name, position, workspace, view, workspaces,
        plots: [], data: [], controls: [], usesTimeline: false,
      };
      for (const [key, entry] of entries) {
        const reference = typeof entry === "string";
        if (reference && !Object.hasOwn(selected.modules ?? {}, entry)) {
          throw new Error("面板 " + name + " 引用了未注册的组件 " + entry + "。");
        }
        const id = reference && Array.isArray(modules) ? entry : key;
        const spec = reference ? selected.modules[entry] : entry;
        const widget = mountModule(panel, id, spec, reference ? entry : id);
        if (spec.span !== undefined) {
          if (!Number.isInteger(spec.span) || spec.span < 1) throw new Error("模块 " + id + " 的跨度无效。");
          widget.classList.remove("wide");
          widget.style.setProperty("--span", Math.min(spec.span, columns));
          widget.style.setProperty("--mobile-span", Math.min(spec.span, mobileColumns));
        }
        grid.append(widget);
      }

      if (position === "topbar") {
        const group = document.createElement("div");
        group.className = "topbar-panel";
        if (label) {
          group.setAttribute("role", "group");
          group.setAttribute("aria-label", label);
        }
        for (const widget of [...grid.children]) {
          widget.classList.remove("wide");
          widget.style.removeProperty("--span");
          widget.style.removeProperty("--mobile-span");
          group.append(widget);
        }
        targets[slot === "mode" ? "topbarMode" : "topbarDevice"].append(group);
        panel.node = group;
        panel.workspaces = workspaces ?? ["*"];
        panels.push(panel);
        continue;
      }

      const node = document.createElement("section");
      node.className = "registered-panel workspace-panel";
      panel.node = node;
      if (label) {
        const heading = document.createElement("h2");
        heading.textContent = label;
        node.setAttribute("aria-label", label);
        node.append(heading);
        panel.heading = heading;
      }
      if (!workspace) addCurvePicker(panel);
      node.append(grid);
      targets.workspace.append(node);
      panels.push(panel);
    }
    updateTimeline();
  }

  function registerChannel(id, spec) {
    const index = channels.length;
    channelIndices.set(id, index);
    channels.push(channelFor(id, spec));
    return index;
  }

  function mountModule(panel, id, spec, moduleId) {
    let widget;
    if (spec.type === "curve") {
      const channelId = spec.channel ?? moduleId;
      let index = channelIndices.get(channelId);
      if (index === undefined) {
        if (spec.channel !== undefined || selected.channels !== undefined) {
          throw new Error("曲线 " + id + " 引用了未注册的采样通道 " + channelId + "。");
        }
        index = registerChannel(channelId, spec);
      }
      const chart = chartFor(id, spec, selected.intervalMs, channels[index]);
      widget = chartView(document, chart);
      panel.plots.push({ ...widget, chart, index });
      panel.usesTimeline = true;
      bindPlotNavigation(widget.canvas, chart.windowMs);
      observer.observe(widget.canvas);
      widget.node.classList.toggle("wide", spec.wide ?? true);
    } else if (spec.type === "status") {
      widget = statusView(document, spec);
      widget.update([], "等待连接");
      statuses.push(widget);
      widget.node.classList.toggle("wide", spec.wide ?? true);
    } else if (spec.type === "alarms") {
      widget = alarmView(document, id, spec, (action) => requestControl(action));
      panel.data.push(widget);
      alarms.push(widget);
    } else if (spec.type === "parameters") {
      if (typeof selected.write !== "function" || typeof selected.status !== "function") {
        throw new Error("参数面板 " + id + " 需要适配器提供 write 和 status 回调。");
      }
      widget = parameterView(document, id, spec, requestControl);
      parameterPanels.push(widget);
    } else if (spec.type === "diagnostics") {
      widget = diagnosticsView(document, spec);
      diagnostics.push(widget);
    } else if (spec.type === "note") {
      widget = noteView(document, spec);
      widget.node.classList.toggle("wide", spec.wide ?? true);
    } else if (spec.type === "stack") {
      /* 把一个面板的模块竖着叠成一栏；card 变体合并成一张面板。
       * 用于"左侧控制 + 右侧地图/曲线"这种状态空间布局。 */
      const node = document.createElement("div");
      node.className = "module-stack" + (spec.card ? " card" : "") + (spec.fill ? " fill" : "");
      if (spec.label) {
        const title = document.createElement("h3");
        title.className = "stack-title";
        title.textContent = spec.label;
        node.append(title);
      }
      const stackColumns = spec.columns ?? 1;
      if (!Number.isInteger(stackColumns) || stackColumns < 1) {
        throw new Error("堆叠模块 " + id + " 的列数无效。");
      }
      node.style.setProperty("--stack-columns", stackColumns);
      if (typeof spec.rows === "string" && spec.rows.trim()) {
        node.style.gridTemplateRows = spec.rows;
      }
      for (const [childId, entry] of Object.entries(spec.modules ?? {})) {
        const reference = typeof entry === "string";
        const childSpec = reference ? selected.modules?.[entry] : entry;
        if (!childSpec) throw new Error("堆叠模块 " + id + " 引用了未注册的组件 " + entry + "。");
        node.append(mountModule(panel, reference ? entry : childId, childSpec, reference ? entry : childId));
      }
      widget = { node };
      widget.node.classList.toggle("wide", Boolean(spec.wide));
    } else if (spec.type === "console") {
      const send = ({ text, bytes, display, encoding }) => {
        const serial = ui.transport.value === "serial";
        if (!serial && !selected.command) return false;
        const raw = serial && (encoding === "hex" || !selected.command);
        const run = raw ? async (api) => {
          await api.sendRaw(bytes, display);
          if (selected.status) await api.readback();
        } : (api) => selected.command(api, text.trim());
        return requestControl({ label: "发送命令", run });
      };
      widget = consoleView(document, spec, send);
      widget.node.addEventListener("toggle", refreshConsole);
      consoles.push(widget);
      widget.node.classList.toggle("wide", spec.wide ?? true);
    } else if (spec.type === "image" || spec.type === "svg") {
      widget = imageView(document, id, spec);
      widget.node.classList.toggle("wide", Boolean(spec.wide));
    } else if (spec.type === "xy") {
      widget = xyView(document, id, spec, requestControl, (action) => canRun(connected, action));
      panel.data.push(widget);
      panel.usesTimeline ||= Boolean(spec.points?.some(({ x, y }) => sourceChannel(x) || sourceChannel(y)));
      observer.observe(widget.svg);
      widget.node.classList.toggle("wide", spec.wide ?? true);
    } else if (dataTypes.has(spec.type)) {
      widget = dataView(document, id, spec);
      panel.data.push(widget);
      panel.usesTimeline ||= Boolean(sourceChannel(spec.source) || spec.rows?.some(({ source }) => sourceChannel(source)));
    } else {
      widget = controlView(document, moduleId, spec, requestControl);
      panel.controls.push(widget);
      controls.push(widget);
    }
    widget.node.dataset.module = id;
    return widget.node;
  }

  function updateTimeline() {
    const allowed = modeActive() && activeView === "live" && !needLanding();
    const frames = history?.frames.length ?? 0;
    ui["chart-controls"].hidden = !allowed || !frames ||
      !panels.some(({ node, usesTimeline }) => !node.hidden && usesTimeline);
    renderPlots();
  }

  function addCurvePicker({ node, plots }) {
    if (plots.length < 2) {
      if (plots.length) plots[0].node.dataset.single = "true";
      return;
    }
    const label = document.createElement("label");
    const select = document.createElement("select");
    label.className = "chart-picker";
    label.append("显示曲线", select);
    option(select, "", "全部曲线");
    for (const { chart } of plots) option(select, chart.id, chartLabel(chart));
    if (selected.chartMode === "select") select.value = plots[0].chart.id;
    function showPlots() {
      for (const plot of plots) {
        plot.node.hidden = select.value !== "" && plot.chart.id !== select.value;
        plot.node.dataset.single = String(select.value !== "");
      }
      renderPlots();
    }
    select.addEventListener("change", showPlots);
    node.append(label);
    showPlots();
  }

  function seekTime(time) {
    const frames = history?.frames;
    if (!frames?.length) return;
    const bounded = Math.max(frames[0].timelineMs, Math.min(frames.at(-1).timelineMs, Math.round(time)));
    review = { time: bounded, frameIndex: frameIndexAt(frames, bounded) };
    renderPlots();
  }

  function bindPlotNavigation(canvas, windowMs) {
    let drag;
    canvas.addEventListener("pointerdown", (event) => {
      const latest = history?.frames.at(-1);
      if (!latest || !event.isPrimary || event.button !== 0) return;
      drag = { id: event.pointerId, x: event.clientX, time: review?.time ?? latest.timelineMs, history };
      canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener("pointermove", (event) => {
      if (!drag || drag.id !== event.pointerId || drag.history !== history) return;
      const distance = drag.x - event.clientX;
      if (!drag.active && Math.abs(distance) < 4) return;
      drag.active = true;
      seekTime(drag.time + distance * windowMs / canvas.clientWidth);
    });
    canvas.addEventListener("lostpointercapture", () => { drag = undefined; });
    canvas.addEventListener("wheel", (event) => {
      if (!event.shiftKey && Math.abs(event.deltaX) <= Math.abs(event.deltaY)) return;
      const distance = event.deltaX || event.deltaY;
      const latest = history?.frames.at(-1);
      if (!latest || !distance || event.ctrlKey) return;
      event.preventDefault();
      const width = canvas.clientWidth;
      const unit = event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? width : 1;
      seekTime((review?.time ?? latest.timelineMs) + distance * unit * windowMs / width);
    }, { passive: false });
  }

  function renderPlots() {
    if (plotFrame || lifetime.signal.aborted) return;
    plotFrame = view.requestAnimationFrame(() => {
      plotFrame = 0;
      const frames = history?.frames ?? [];
      const first = frames[0]?.timelineMs ?? 0;
      const latest = frames.at(-1)?.timelineMs ?? 0;
      const range = review ?? { time: latest, frameIndex: frames.length - 1 };
      const frame = frames[range.frameIndex];
      const read = (source) => typeof source === "string" ? connected?.values[source] :
        frame?.points[channelIndices.get(sourceChannel(source))]?.values[source?.series];
      const slider = ui["time-slider"];
      slider.min = first;
      slider.max = latest;
      slider.value = range.time;
      slider.disabled = first === latest;
      const seconds = (range.time / 1000).toFixed(2);
      slider.setAttribute("aria-valuetext", seconds + " 秒");
      ui["time-readout"].textContent = seconds + " / " + (latest / 1000).toFixed(2) + " 秒";
      const recording = captureState === "recording";
      ui.follow.textContent = recording ? (review ? "回到实时" : "暂停画面") : "跳到末尾";
      ui.follow.disabled = !frames.length || (!recording && !review);
      root.dataset.pidHistory = Boolean(frames.length);

      for (const panel of panels) {
        if (panel.node.hidden) continue;
        for (const { update } of panel.data) update(read);
        for (const { node, canvas, values, error, message, chart, index } of panel.plots) {
          if (node.hidden) continue;
          const point = frame?.points[index];
          for (const [key, field] of values) field.textContent = formatValue(point?.values[key]);
          if (error) error.textContent = formatValue(point ? point.values.target - point.values.actual : NaN);
          message.hidden = drawPlot(canvas, frames, chart, index, range);
          message.textContent = frames.length ? "这段时间暂无有效采样" :
            sampleMessage || (recording ? "等待采样数据" : "等待采集");
        }
      }
    });
  }

  function refreshConsole() {
    for (const { update } of consoles) update(messages);
  }

  function record(mark, text) {
    if (!text) return;
    if (captureState === "recording") history.record(mark, text);
    messages.push({ mark, text });
    if (messages.length > 70) messages.shift();
    refreshConsole();
  }

  function context(session, signal) {
    const { wire } = session;
    const api = {
      signal,
      memory: session.memory,
      values: session.values,
      /* 界面当前所在循迹页对应的 MODE（光电 0 / 地图 1 / 混合 2；不在循迹页为
       * undefined）。用 getter 而不是快照：动作执行的时刻要以当时的页面为准。
       * 适配器可以拿它和 values.mapMode（设备实际值）比对，杜绝
       * "页面显示地图模式、车却按光电循迹跑"。 */
      get desiredMode() {
        return activeGroup === "track" ? activeTrack?.mode : undefined;
      },
      publish(values) {
        signal.throwIfAborted();
        publishValues(session, values);
        updateControls();
      },
      ask: (command, accept, timeout) => wire.ask(command, accept, signal, timeout),
      send(command) {
        signal.throwIfAborted();
        return wire.send(command);
      },
      sendRaw(bytes, label) {
        signal.throwIfAborted();
        return wire.sendRaw(bytes, label);
      },
      progress(text) {
        signal.throwIfAborted();
        notice(text);
      },
      log(text) {
        signal.throwIfAborted();
        record("事件", text);
      },
      sources() {
        signal.throwIfAborted();
        if (!readSources) throw new Error("当前页面未提供配置文件读取功能。");
        return readSources(session.id, signal);
      },
    };
    api.readback = async () => {
      signal.throwIfAborted();
      if (typeof session.adapter.status !== "function") {
        throw new Error("配置回读需要适配器提供 status 回调。");
      }
      const report = await session.adapter.status(api);
      signal.throwIfAborted();
      if (!report || typeof report !== "object" || !report.values ||
          typeof report.values !== "object" || Array.isArray(report.values)) {
        throw new Error("设备状态回读必须包含 values 对象。");
      }
      showStatus(session, report, true);
      session.readbackCount++;
      return report.values;
    };
    api.configure = async (changes) => {
      signal.throwIfAborted();
      if (typeof session.adapter.write !== "function" || typeof session.adapter.status !== "function") {
        throw new Error("配置写入需要适配器提供 write 和 status 回调。");
      }
      if (!changes || typeof changes !== "object" || Array.isArray(changes) || !Object.keys(changes).length) {
        throw new Error("配置写入内容无效。");
      }
      for (const [key, value] of Object.entries(changes)) {
        if (!isConfirmedValue(value)) throw new Error("配置值必须是数值、布尔值或文本。");
        session.unconfirmed.set(key, typeof value);
        session.pendingConfiguration.add(key);
      }
      updateControls();
      try {
        await session.adapter.write(api, changes);
      } catch (writeError) {
        if (signal.aborted) throw writeError;
        try {
          await api.readback();
        } catch (readbackError) {
          throw new Error("配置写入失败。状态回读也失败。 " + writeError.message + " " + readbackError.message);
        }
        throw writeError;
      }
      signal.throwIfAborted();
      return api.readback();
    };
    return api;
  }

  function publishValues(session, values, confirmed = false) {
    for (const [key, value] of Object.entries(values ?? {})) {
      const expectedType = session.unconfirmed.get(key);
      if (expectedType) {
        if ((session.pendingConfiguration.has(key) && !confirmed) ||
            typeof value !== expectedType || !isConfirmedValue(value)) continue;
        session.unconfirmed.delete(key);
        session.pendingConfiguration.delete(key);
      }
      session.values[key] = value;
    }
  }

  /* 界面所在页 ↔ 固件实际 MODE 的自愈。
   *
   * 为什么需要：切到「地图」页时会发 MODE 1，但如果那一刻设备还在上一次
   * STOP 的减速斜坡里（RUN=3）、或者链路抖了一下，固件会回 ERR，
   * 而界面已经切过去了 —— 于是"页面显示地图模式、车其实是光电循迹在跑"，
   * 人还以为地图在控制（2026-11-24 实车就这样白跑了两轮）。
   * 现在每次状态回读都比对一次：不一致、设备没在跑、也没有别的任务在排队，
   * 就补发 MODE。成功与否都会在下一次回读里体现，天然收敛。
   * 两次补发之间留 1.5s 间隔，避免固件一直拒绝时疯狂重试。 */
  function reconcileMode(session) {
    if (connected !== session || !session.ready) return;
    if (activeGroup !== "track" || activeTrack?.mode === undefined) return;
    const want = activeTrack.mode;
    const have = Number(session.values.mapMode);
    if (Number.isFinite(have) && have === want) return;
    /* 只挡"会动电机"的任务；状态回读本身是个 status 任务，本函数正是从它里面
     * 调用的，挡掉 status 就永远补发不了。 */
    const kind = session.job?.kind;
    if (kind === "control" || kind === "stop") return;
    if (session.queue.length) return;                   /* 已经在排队，别插队 */
    if (session.values.runOn) return;                   /* 车在跑，不许切来源 */
    if (modePending) return;                            /* 已经在发了 */
    if (session.modeRetryAt && performance.now() < session.modeRetryAt) return;
    session.modeRetryAt = performance.now() + 1500;
    requestMode(activeTrack);
  }

  function showStatus(session, report, confirmed = false) {
    publishValues(session, report.values, confirmed);
    if (report.running !== undefined) session.mayRun = Boolean(report.running);
    reconcileMode(session);
    const time = "更新于 " + clock();
    for (const { update } of statuses) update(report.rows ?? [], time);
    /* STATUS 回读后同步开关、参数和实时读数；否则合并后的平衡/发车按钮
     * 只能等下一次人工操作才刷新。 */
    updateControls();
    if (confirmed && session.pendingConfiguration.size) {
      throw new Error("设备状态回读未包含配置项 " + Array.from(session.pendingConfiguration).join("、") + "。");
    }
  }

  function statusTime(text) {
    for (const { time } of statuses) time.textContent = text;
  }

  function addSample(sample) {
    if (captureState !== "recording" || !channels.length) return;
    history.add(sample);
    sampleMessage = "";
    captureNotice("采集中 · " + history.frames.length + " 帧");
    updateTimeline();
  }

  function sampleError(error) {
    sampleMessage = error.message;
    captureNotice("采样失败。 " + error.message, true);
    renderPlots();
  }

  function receiveFrame(session, text, frame) {
    if (connected !== session) return;
    record("接收", text);
    /* 有 ask 在等回执 = 系统/自动轮询的回包；没有 = 手敲命令的回包或主动上报。 */
    onFrame?.(text, { system: Boolean(session.wire.awaiting?.()) });
    if (!session.adapter.onFrame) return;
    try {
      const report = session.adapter.onFrame(frame, session.memory);
      if (report?.status || report?.values) {
        if (report.status) showStatus(session, report.status);
        publishValues(session, report.values);
        updateControls();
      }
      if (report?.sample) addSample(report.sample);
    } catch (error) {
      session.wire?.noteParseError();
      if (captureState === "recording") sampleError(error);
      else notice("报文解析失败。 " + error.message, true);
    }
  }

  async function toggleConnection() {
    if (connected) {
      const session = connected;
      if (!session.ready || session.mayRun || session.held.size) return;
      session.ready = false;
      session.closing = true;
      session.opening.abort();
      session.job?.controller.abort();
      updateControls();
      const [closed] = await Promise.allSettled([session.wire.close(), saveCapture()]);
      if (connected !== session) return;
      connected = undefined;
      statusTime("连接已断开");
      captureNotice("未连接设备。");
      notice(closed.status === "fulfilled" ? "设备连接已断开。" : closed.reason.message, closed.status !== "fulfilled");
      updateControls();
      return;
    }

    const kind = ui.transport.value;
    const config = { ...transports.get(kind).preset };
    for (const field of transportFields.elements) {
      const { name, value } = field;
      if (config[name] != null && value === field.defaultValue) continue;
      config[name] = field.type === "number" ? (value ? field.valueAsNumber : undefined) : value.trim();
    }
    const session = {
      id: ui.adapter.value, adapter: selected, memory: {}, values: Object.create(null), unconfirmed: new Map(),
      pendingConfiguration: new Set(),
      readbackCount: 0,
      nextStatus: Infinity, nextSample: 0, opening: new AbortController(), queue: [], held: new Map(),
    };
    connected = session;
    const signal = session.opening.signal;
    for (const { update } of statuses) update([], "等待设备状态");
    updateControls();
    notice("");
    try {
      session.wire = await connectDevice(kind, config, selected.codec, {
        signal, openNetwork, adapterId: session.id,
        onReceive: (text, frame) => receiveFrame(session, text, frame),
        onSend: (text) => { if (connected === session) record("发送", text); },
        onStats: (stats) => {
          if (connected !== session) return;
          session.stats = lastStats = stats;
          for (const diagnostic of diagnostics) diagnostic.update(stats);
        },
        onLost: (reason) => {
          if (connected !== session) return;
          session.opening.abort();
          session.job?.controller.abort();
          connected = undefined;
          statusTime("连接已断开");
          captureNotice("连接已断开。");
          notice(session.mayRun ? reason + " 设备状态待确认。" : reason, true);
          void saveCapture();
          updateControls();
        },
      });
      signal.throwIfAborted();
      if (session.adapter.status) {
        const report = await session.adapter.status(context(session, signal));
        signal.throwIfAborted();
        if (typeof session.adapter.write === "function" &&
            (!report?.values || typeof report.values !== "object" || Array.isArray(report.values))) {
          throw new Error("提供 write 回调的适配器必须在 status 回读中返回 values 对象。");
        }
        showStatus(session, report, true);
      }
      session.ready = true;
      captureNotice("已连接，可开始采集。");
      /* 离线选好循迹来源后，连接成功时把 MODE 补发给设备。 */
      autoCapture();
      if (selected.workspaces && activeGroup === "track" && activeTrack?.mode !== undefined &&
          Number(session.values.mapMode) !== activeTrack.mode) {
        requestMode(activeTrack);
      }
    } catch (error) {
      await session.wire?.close().catch(() => {});
      if (connected === session) {
        connected = undefined;
        statusTime("等待连接");
        const canceled = error.name === "AbortError";
        notice(canceled ? "连接已取消。" : error.message, !canceled);
      }
    } finally {
      updateControls();
    }
  }

  async function perform(session, kind, task) {
    const controller = new AbortController();
    session.job = { kind, controller };
    updateControls();
    try {
      await task(context(session, controller.signal));
    } catch (error) {
      if (connected === session && !controller.signal.aborted) {
        if (kind === "status") statusTime("状态回执待确认");
        else if (kind === "sample") sampleError(error);
        else notice(error.message, true);
      }
    } finally {
      session.job = undefined;
      runQueuedControl(session);
    }
  }

  function requestControl(action, value, release = false) {
    /* local 按键只改界面（例如换个赛道图），没连设备也能点。 */
    if (action.local) {
      if (action.key !== undefined) localValues.set(action.key, value);
      action.run(undefined, value);
      updateControls();
      return true;
    }
    const session = connected;
    if (!session?.ready) return false;
    let contact;
    if (release) {
      contact = session.held.get(action);
      if (!contact) return false;
      session.held.delete(action);
    } else {
      if (!canRun(session, action)) return false;
      if (action.hold) {
        contact = { started: false };
        session.held.set(action, contact);
      }
    }
    if (action.stop) {
      session.queue.length = 0;
      session.held.clear();
    }
    session.queue.push({ action, value, contact, release });
    const job = session.job;
    if (action.stop || job?.kind === "status" || job?.kind === "sample") job?.controller.abort();
    runQueuedControl(session);
    return true;
  }

  function runQueuedControl(session) {
    if (connected === session && session.ready && !session.job) {
      while (session.queue.length) {
        const command = session.queue.shift();
        const { action, contact, release } = command;
        if (release ? contact.started : enabledByAdapter(session, action)) {
          if (contact) contact.started = true;
          runControl(session, command);
          return;
        }
        if (contact && session.held.get(action) === contact) session.held.delete(action);
      }
    }
    updateControls();
  }

  function runControl(session, { action, value }) {
    const key = action.key;
    const readbackCount = session.readbackCount;
    if (key !== undefined) session.unconfirmed.set(key, typeof value);
    void perform(session, action.stop ? "stop" : "control", async (api) => {
      try {
        notice("正在" + action.label + "…");
        if (action.motion) session.mayRun = true;
        const result = await action.run(api, value);
        api.signal.throwIfAborted();
        const confirmed = result?.value ?? result;
        if (key !== undefined && session.readbackCount === readbackCount &&
            typeof confirmed === typeof value && isConfirmedValue(confirmed)) {
          publishValues(session, { [key]: confirmed }, true);
        }
        if (action.stop) session.mayRun = false;
        const autoRecord = typeof action.record === "function" ? action.record(result) : action.record;
        if (autoRecord) startCapture();
        const message = typeof result === "string" ? result : result?.message;
        notice(message ?? (session.unconfirmed.has(key) ? "等待设备确认。" : "操作已完成。"));
      } finally {
        session.nextStatus = session.readbackCount === readbackCount ? 0 :
          captureState === "recording" ? performance.now() + (session.adapter.statusIntervalMs ?? 500) : Infinity;
      }
    });
  }

  function startCapture() {
    if (!connected?.ready || captureState !== "idle") return;
    history = new Capture(connected.adapter.label, connected.wire.name, channels);
    review = undefined;
    captureState = "recording";
    connected.sampleUnavailable = false;
    connected.nextSample = 0;
    connected.nextStatus = channels.length && connected.adapter.sample ? performance.now() +
      (connected.adapter.statusIntervalMs ?? 500) : 0;
    sampleMessage = "";
    clearDownloads();
    captureNotice("正在采集。");
    updateControls();
    updateTimeline();
  }

  function download(content, type) {
    const url = view.URL.createObjectURL(new view.Blob([content], { type: type + ";charset=utf-8" }));
    downloads.push(url);
    return url;
  }

  async function saveCapture() {
    if (captureState !== "recording" && captureState !== "unsaved") return;
    captureState = "saving";
    if (connected) {
      connected.nextStatus = connected.pendingConfiguration.size ? 0 : Infinity;
      const job = connected.job;
      if (job?.kind === "sample" || job?.kind === "status") job.controller.abort();
    }
    updateControls();
    renderPlots();
    try {
      if (!history.raw.length && !history.frames.length) {
        captureNotice("本轮没有记录。");
      } else {
        const data = history.files();
        const files = saveLogs ? await saveLogs(data, lifetime.signal) : {
          log: download(data.log, "text/plain"),
          csv: data.csv && download("\ufeff" + data.csv, "text/csv"),
        };
        if (lifetime.signal.aborted) return;
        for (const [label, path, name] of [["报文日志", files.log, "status.log"], ["曲线 CSV", files.csv, "pid.csv"]]) {
          if (!path) continue;
          const link = document.createElement("a");
          link.href = path;
          link.download = saveLogs ? "" : name;
          link.textContent = label;
          ui["log-links"].append(link);
        }
        const result = saveLogs ? "已保存本轮记录" : "本轮记录可下载";
        captureNotice(history.frames.length ? result + " · " + history.frames.length + " 帧" : result + "。");
      }
      captureState = "idle";
    } catch (error) {
      captureState = "unsaved";
      captureNotice("写入日志失败。 " + error.message, true);
    } finally {
      updateControls();
      updateTimeline();
    }
  }

  async function pollSamples(session, api) {
    const activeHistory = history;
    try {
      const sample = await session.adapter.sample(api);
      if (api.signal.aborted || captureState !== "recording" || history !== activeHistory) return;
      if (sample === null) {
        session.sampleUnavailable = true;
        sampleMessage = "设备未提供采样数据";
        captureNotice("正在记录设备报文。");
        renderPlots();
      } else if (sample !== undefined) addSample(sample);
    } finally {
      if (!api.signal.aborted) session.nextSample = performance.now() + (session.adapter.intervalMs ?? 50);
    }
  }

  const timer = view.setInterval(() => {
    const session = connected;
    if (!session?.ready) return;
    if (paused?.()) {
      const job = session.job;
      if (job?.kind === "status" || job?.kind === "sample") job.controller.abort();
      return;
    }
    if (session.job) return;
    const now = performance.now();
    const sampleDue = captureState === "recording" && channels.length && session.adapter.sample &&
      !session.sampleUnavailable && now >= session.nextSample;
    if (session.adapter.status && now >= session.nextStatus && (!sampleDue || session.nextStatus <= session.nextSample)) {
      void perform(session, "status", async (api) => {
        try {
          const report = await session.adapter.status(api);
          if (!api.signal.aborted) showStatus(session, report, true);
        } finally {
          if (!api.signal.aborted) session.nextStatus = captureState === "recording" || session.pendingConfiguration.size ?
            performance.now() + (session.adapter.statusIntervalMs ?? 500) : Infinity;
        }
      });
    } else if (sampleDue) {
      void perform(session, "sample", (api) => pollSamples(session, api));
    }
  }, 25);

  for (const [key, adapter] of entries) option(ui.adapter, key, adapter.label);
  for (const button of themeButtons) {
    button.addEventListener("click", () => {
      themeChoice = button.dataset.themeChoice;
      try {
        view.localStorage.setItem(themeKey, themeChoice);
      } catch { /* 当前页面保留选择。 */ }
      updateTheme();
    });
  }
  systemTheme.addEventListener("change", updateTheme, { signal: lifetime.signal });
  ui.adapter.addEventListener("change", selectAdapter);
  ui.transport.addEventListener("change", selectTransport);
  ui["time-slider"].addEventListener("input", (event) => seekTime(event.target.valueAsNumber));
  ui.follow.addEventListener("click", () => {
    const latest = history?.frames.at(-1);
    if (!latest) return;
    if (captureState === "recording" && !review) {
      seekTime(latest.timelineMs);
    } else {
      review = undefined;
      renderPlots();
    }
  });
  ui.setup.addEventListener("submit", (event) => {
    event.preventDefault();
    void toggleConnection();
  });
  ui.capture.addEventListener("click", () => {
    if (captureState === "idle") startCapture();
    else void saveCapture();
  });
  ui.diagnose.addEventListener("click", switchDevice);
  for (const button of ui["mode-views"].querySelectorAll("[data-mode-view]")) {
    button.addEventListener("click", () => switchView(button.dataset.modeView));
  }
  view.addEventListener("beforeunload", (event) => {
    if (captureState !== "idle" || connected?.mayRun || connected?.held.size) event.preventDefault();
  }, { signal: lifetime.signal });
  updateTheme();
  selectAdapter();

  return async function unmount() {
    if (lifetime.signal.aborted) return;
    if (connected?.held.size) throw new Error("请先松开按键。");
    if (connected?.mayRun) throw new Error("请先停止设备。");
    const session = connected;
    connected = undefined;
    lifetime.abort();
    session?.opening.abort();
    session?.job?.controller.abort();
    view.clearInterval(timer);
    view.cancelAnimationFrame(plotFrame);
    observer.disconnect();
    clearDownloads();
    root.classList.remove("pid-visualizer");
    delete root.dataset.pidTheme;
    delete root.dataset.pidHistory;
    root.replaceChildren();
    await session?.wire?.close();
    return history?.files();
  };
}

export { mountDeviceConsole as mountPidVisualizer };
