import { connectDevice } from "./transport.mjs";
import { Capture, chartsFor, drawPlot, formatValue, frameIndexAt } from "./telemetry.mjs";

const dashboard = `
  <header class="topbar">
    <div class="masthead">
      <div class="brand"><span class="brand-mark" aria-hidden="true"></span><h1>BalanceCar 调参</h1></div>
      <div class="connection-indicator" data-ui="connection" role="status"></div>
    </div>
  </header>
  <div class="dashboard">
    <aside class="sidebar" aria-label="连接与控制">
      <section class="panel setup">
        <h2>连接设备</h2>
        <label>项目适配器<select data-ui="adapter"></select></label>
        <label>连接方式<select data-ui="transport"></select></label>
        <button type="button" class="primary" data-ui="connect"></button>
        <p class="help" data-ui="notice" role="status"></p>
      </section>
      <section class="panel" data-ui="actions-panel" hidden>
        <h2>设备控制</h2>
        <div class="actions" data-ui="actions"></div>
      </section>
    </aside>
    <div class="main-column">
      <section class="chart-panel">
        <div class="panel-heading">
          <div>
            <h2 data-ui="capture-title"></h2>
            <div class="capture-meta">
              <span data-ui="capture-status" aria-live="polite"></span>
              <div class="log-links" data-ui="log-links"></div>
            </div>
          </div>
          <button type="button" class="primary" data-ui="capture">开始采集</button>
        </div>
        <div class="chart-controls" data-ui="chart-controls" hidden>
          <label class="chart-picker" data-ui="chart-picker" hidden>
            显示曲线<select data-ui="chart-select"></select>
          </label>
          <div class="time-controls">
            <div class="timeline">
              <div class="timeline-label"><span>采集时间</span><output data-ui="time-readout"></output></div>
              <input type="range" data-ui="time-slider" min="0" max="0" step="1" value="0" aria-label="采集时间">
            </div>
            <button type="button" data-ui="follow">暂停画面</button>
          </div>
        </div>
        <div class="charts" data-ui="charts"></div>
      </section>
      <section class="panel status-panel" data-ui="status-panel" hidden>
        <div class="panel-heading"><h2>设备状态</h2><span data-ui="status-time"></span></div>
        <dl data-ui="overview" class="overview"></dl>
      </section>
      <details class="panel console" data-ui="console">
        <summary>原始报文</summary>
        <pre data-ui="messages" aria-label="最近收发报文"></pre>
        <form data-ui="command-form" hidden>
          <input data-ui="command" aria-label="设备命令" placeholder="输入一条设备命令"
            autocomplete="off" spellcheck="false" required>
          <button data-ui="send">发送</button>
        </form>
      </details>
    </div>
  </div>`;

const transportLabels = { serial: "蓝牙 SPP / COM 串口" };
const clock = () => new Date().toLocaleTimeString("zh-CN", { hour12: false });
const chartLabel = ({ label, unit }) => unit ? label + "（" + unit + "）" : label;

function definition(document, label, value) {
  const cell = document.createElement("div");
  const term = document.createElement("dt");
  const description = document.createElement("dd");
  term.textContent = label;
  description.textContent = value;
  cell.append(term, description);
  return cell;
}

function chartView(document, chart) {
  const node = document.createElement("article");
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
  for (const { key, label, color, stepped } of chart.series) {
    const cell = definition(document, label, "—");
    const swatch = document.createElement("i");
    swatch.style.borderColor = color;
    swatch.classList.toggle("stepped", stepped);
    swatch.setAttribute("aria-hidden", "true");
    cell.firstElementChild.prepend(swatch);
    cell.lastChild.style.color = color;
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

export function mountPidVisualizer(root, adapters, { readSources, saveLogs } = {}) {
  const entries = Object.entries(adapters);
  if (!entries.length) throw new Error("请至少注册一个项目适配器。");
  const document = root.ownerDocument;
  const view = document.defaultView;
  const lifetime = new AbortController();
  root.classList.add("pid-visualizer");
  root.innerHTML = dashboard;
  const ui = Object.fromEntries([...root.querySelectorAll("[data-ui]")].map((node) => [node.dataset.ui, node]));
  const option = (select, value, label) => select.add(new view.Option(label, value));
  const messages = [];
  const downloads = [];
  let selected;
  let connected;
  let history;
  let review;
  let captureState = "idle";
  let sampleMessage = "";
  let plotFrame = 0;
  let charts = [];
  let plots = [];
  let actionButtons = [];
  const observer = new view.ResizeObserver(renderPlots);

  function notice(text, error = false) {
    ui.notice.textContent = text;
    ui.notice.dataset.error = error;
  }

  function captureNotice(text, error = false) {
    ui["capture-status"].textContent = text;
    ui["capture-status"].dataset.error = error;
  }

  function updateControls() {
    const ready = Boolean(connected?.ready);
    const job = connected?.job?.kind;
    const busy = job === "control" || job === "stop";
    const queued = connected?.queued;
    ui.adapter.disabled = Boolean(connected) || captureState !== "idle";
    ui.transport.disabled = Boolean(connected);
    const kind = ui.transport.value;
    const connectLabel = kind === "serial" ? "选择并连接串口" : "连接设备";
    ui.connect.textContent = connected ? (ready ? "断开连接" : connected.closing ? "正在断开…" : "连接中…") : connectLabel;
    ui.connect.disabled = connected ? !ready || connected.mayRun || busy || Boolean(queued) : !kind;
    ui.connection.textContent = ready ? "已连接 · " + connected.wire.name : connected ?
      ui.connect.textContent : "未连接";
    ui.connection.dataset.online = ready;
    ui.capture.textContent = ({ idle: "开始采集", recording: "停止采集", saving: "正在保存…", unsaved: "重试保存" })[captureState];
    ui.capture.disabled = captureState === "saving" || (captureState === "idle" && !ready);
    ui.command.disabled = ui.send.disabled = !ready || busy || Boolean(queued);
    for (const [button, action] of actionButtons) {
      button.disabled = !ready || (action.stop ? job === "stop" || Boolean(queued?.stop) : busy || Boolean(queued));
    }
  }

  function clearDownloads() {
    for (const url of downloads.splice(0)) view.URL.revokeObjectURL(url);
    ui["log-links"].replaceChildren();
  }

  function selectAdapter() {
    selected = adapters[ui.adapter.value];
    history = undefined;
    review = undefined;
    sampleMessage = "";
    messages.length = 0;
    ui.messages.textContent = "";
    ui.command.value = "";
    clearDownloads();
    captureNotice("连接设备后可开始采集。");
    notice("");
    ui.transport.replaceChildren();
    for (const [kind, config] of Object.entries(selected.transports ?? {})) {
      option(ui.transport, kind, config.label ?? transportLabels[kind] ?? kind);
    }
    ui.actions.replaceChildren();
    actionButtons = (selected.actions ?? []).map((action) => {
      const button = document.createElement("button");
      button.type = "button";
      button.textContent = action.label;
      button.classList.toggle("stop", Boolean(action.stop));
      button.classList.toggle("wide", Boolean(action.wide));
      button.addEventListener("click", () => requestControl(action));
      ui.actions.append(button);
      return [button, action];
    });
    ui["actions-panel"].hidden = !actionButtons.length;
    ui["status-panel"].hidden = !selected.status;
    ui["status-time"].textContent = "等待连接";
    ui.overview.replaceChildren();
    ui.console.hidden = selected.console === false;
    ui["command-form"].hidden = !selected.command;

    charts = chartsFor(selected);
    const pickChart = charts.length > 1;
    ui["capture-title"].textContent = charts.length ? "PID 曲线" : "采集记录";
    ui["chart-controls"].hidden = !charts.length;
    ui["chart-picker"].hidden = !pickChart;
    ui["chart-select"].replaceChildren();
    if (pickChart) {
      option(ui["chart-select"], "", "全部曲线");
      charts.forEach((chart, index) => option(ui["chart-select"], index, chartLabel(chart)));
      if (selected.chartMode === "select") ui["chart-select"].value = "0";
    }
    plots = charts.map((chart) => chartView(document, chart));
    observer.disconnect();
    ui.charts.replaceChildren(...plots.map(({ node }) => node));
    plots.forEach(({ canvas }, index) => {
      bindPlotNavigation(canvas, charts[index].windowMs);
      observer.observe(canvas);
    });
    showPlots();
    updateControls();
  }

  function showPlots() {
    const choice = ui["chart-select"].value;
    plots.forEach(({ node }, index) => {
      node.hidden = choice !== "" && index !== Number(choice);
    });
    ui.charts.dataset.single = charts.length === 1 || choice !== "";
    renderPlots();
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
      if (!plots.length) return;
      const frames = history?.frames ?? [];
      const first = frames[0]?.timelineMs ?? 0;
      const latest = frames.at(-1)?.timelineMs ?? 0;
      const range = review ?? { time: latest, frameIndex: frames.length - 1 };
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
      ui.charts.dataset.hasHistory = Boolean(frames.length);

      plots.forEach(({ node, canvas, values, error, message }, index) => {
        if (node.hidden) return;
        const point = frames[range.frameIndex]?.points[index];
        for (const [key, field] of values) field.textContent = formatValue(point?.values[key]);
        if (error) error.textContent = formatValue(point ? point.values.target - point.values.actual : NaN);
        message.hidden = drawPlot(canvas, frames, charts[index], index, range);
        message.textContent = frames.length ? "这段时间暂无有效采样" :
          sampleMessage || (recording ? "等待采样数据" : "等待采集");
      });
    });
  }

  function refreshConsole() {
    if (!ui.console.open) return;
    ui.messages.textContent = messages.join("\n");
    ui.messages.scrollTop = ui.messages.scrollHeight;
  }

  function record(mark, text) {
    if (!text) return;
    if (captureState === "recording") history.record(mark, text);
    messages.push(mark + "  " + text);
    if (messages.length > 70) messages.shift();
    refreshConsole();
  }

  function context(session, signal) {
    const { wire } = session;
    return {
      signal,
      memory: session.memory,
      ask: (command, accept, timeout) => wire.ask(command, accept, signal, timeout),
      send(command) {
        signal.throwIfAborted();
        return wire.send(command);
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
  }

  function showStatus(session, report) {
    const rows = report.rows.map(([label, value]) => definition(document, label, value ?? "—"));
    if (report.running !== undefined) session.mayRun = Boolean(report.running);
    ui["status-panel"].hidden = false;
    ui["status-time"].textContent = "更新于 " + clock();
    ui.overview.replaceChildren(...rows);
  }

  function addSample(sample) {
    if (captureState !== "recording" || !charts.length) return;
    history.add(sample);
    sampleMessage = "";
    captureNotice("采集中 · " + history.frames.length + " 帧");
    renderPlots();
  }

  function sampleError(error) {
    sampleMessage = error.message;
    captureNotice("采样失败。 " + error.message, true);
    renderPlots();
  }

  function receiveFrame(session, text, frame) {
    if (connected !== session) return;
    record("接收", text);
    if (!session.adapter.onFrame) return;
    try {
      const report = session.adapter.onFrame(frame, session.memory);
      if (report?.status) {
        showStatus(session, report.status);
        updateControls();
      }
      if (report?.sample) addSample(report.sample);
    } catch (error) {
      if (captureState === "recording") sampleError(error);
      else notice("报文解析失败。 " + error.message, true);
    }
  }

  async function toggleConnection() {
    if (connected) {
      const session = connected;
      if (!session.ready || session.mayRun) return;
      session.ready = false;
      session.closing = true;
      session.opening.abort();
      session.job?.controller.abort();
      updateControls();
      const [closed] = await Promise.allSettled([session.wire.close(), saveCapture()]);
      if (connected !== session) return;
      connected = undefined;
      ui["status-time"].textContent = "连接已断开";
      notice(closed.status === "fulfilled" ? "设备连接已断开。" : closed.reason.message, closed.status !== "fulfilled");
      updateControls();
      return;
    }

    const kind = ui.transport.value;
    const session = { id: ui.adapter.value, adapter: selected, memory: {}, nextStatus: Infinity, nextSample: 0,
      opening: new AbortController() };
    connected = session;
    const signal = session.opening.signal;
    ui.overview.replaceChildren();
    ui["status-time"].textContent = "等待设备状态";
    updateControls();
    notice("");
    try {
      session.wire = await connectDevice(kind, selected.transports[kind], selected.codec, {
        onReceive: (text, frame) => receiveFrame(session, text, frame),
        onSend: (text) => { if (connected === session) record("发送", text); },
        onLost: (reason) => {
          if (connected !== session) return;
          session.opening.abort();
          session.job?.controller.abort();
          connected = undefined;
          ui["status-time"].textContent = "连接已断开";
          notice(session.mayRun ? reason + " 设备状态待确认。" : reason, true);
          void saveCapture();
          updateControls();
        },
      });
      signal.throwIfAborted();
      if (session.adapter.status) {
        const report = await session.adapter.status(context(session, signal));
        signal.throwIfAborted();
        showStatus(session, report);
      }
      session.ready = true;
    } catch (error) {
      await session.wire?.close().catch(() => {});
      if (connected === session) {
        connected = undefined;
        ui["status-time"].textContent = "等待连接";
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
        if (kind === "status") ui["status-time"].textContent = "状态回执待确认";
        else if (kind === "sample") sampleError(error);
        else notice(error.message, true);
      }
    } finally {
      session.job = undefined;
      if (connected === session && session.ready && session.queued) {
        const action = session.queued;
        session.queued = undefined;
        requestControl(action);
      } else updateControls();
    }
  }

  function requestControl(action) {
    const session = connected;
    if (!session?.ready) return;
    if (session.job) {
      const kind = session.job.kind;
      if ((action.stop && kind !== "stop") || (!session.queued && (kind === "status" || kind === "sample"))) {
        session.queued = action;
        session.job.controller.abort();
        updateControls();
      }
      return;
    }
    void perform(session, action.stop ? "stop" : "control", async (api) => {
      try {
        notice("正在" + action.label + "…");
        if (action.motion) session.mayRun = true;
        const result = await action.run(api);
        api.signal.throwIfAborted();
        if (action.stop) session.mayRun = false;
        const autoRecord = typeof action.record === "function" ? action.record(result) : action.record;
        if (autoRecord) startCapture();
        notice(typeof result === "string" ? result : "操作已完成。");
      } finally {
        session.nextStatus = 0;
      }
    });
  }

  function startCapture() {
    if (!connected?.ready || captureState !== "idle") return;
    history = new Capture(connected.adapter.label, connected.wire.name, charts);
    review = undefined;
    captureState = "recording";
    connected.sampleUnavailable = false;
    connected.nextSample = 0;
    connected.nextStatus = charts.length && connected.adapter.sample ? performance.now() +
      (connected.adapter.statusIntervalMs ?? 500) : 0;
    sampleMessage = "";
    clearDownloads();
    captureNotice("正在采集。");
    updateControls();
    renderPlots();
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
      connected.nextStatus = Infinity;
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
      renderPlots();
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
    if (!session?.ready || session.job) return;
    const now = performance.now();
    const sampleDue = captureState === "recording" && charts.length && session.adapter.sample &&
      !session.sampleUnavailable && now >= session.nextSample;
    if (session.adapter.status && now >= session.nextStatus && (!sampleDue || session.nextStatus <= session.nextSample)) {
      void perform(session, "status", async (api) => {
        try {
          const report = await session.adapter.status(api);
          if (!api.signal.aborted) showStatus(session, report);
        } finally {
          if (!api.signal.aborted) session.nextStatus = captureState === "recording" ?
            performance.now() + (session.adapter.statusIntervalMs ?? 500) : Infinity;
        }
      });
    } else if (sampleDue) {
      void perform(session, "sample", (api) => pollSamples(session, api));
    }
  }, 25);

  for (const [key, adapter] of entries) option(ui.adapter, key, adapter.label);
  ui.adapter.addEventListener("change", selectAdapter);
  ui.transport.addEventListener("change", updateControls);
  ui["chart-select"].addEventListener("change", showPlots);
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
  ui.connect.addEventListener("click", toggleConnection);
  ui.capture.addEventListener("click", () => {
    if (captureState === "idle") startCapture();
    else void saveCapture();
  });
  ui.console.addEventListener("toggle", refreshConsole);
  ui["command-form"].addEventListener("submit", (event) => {
    event.preventDefault();
    const text = ui.command.value.trim();
    if (text && selected.command) requestControl({ label: "发送命令", run: (api) => selected.command(api, text) });
  });
  view.addEventListener("beforeunload", (event) => {
    if (captureState !== "idle" || connected?.mayRun) event.preventDefault();
  }, { signal: lifetime.signal });
  selectAdapter();

  return async function unmount() {
    if (lifetime.signal.aborted) return;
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
    root.replaceChildren();
    await session?.wire?.close();
    return history?.files();
  };
}
