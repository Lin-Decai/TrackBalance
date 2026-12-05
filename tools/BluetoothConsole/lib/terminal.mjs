/* 串口页：手动收发和系统自动轮询分开显示。
 * 手动发送/接收是主窗格；系统轮询（STATUS/MAP/PARAM/PID 等）收进底部可折叠栏，
 * 不把手敲命令的回执和调参页自己的轮询混在一起。 */
const encoder = new TextEncoder();

const MARKUP = `
  <div class="terminal-bar">
    <span class="terminal-state" data-terminal="state">未连接设备</span>
    <button type="button" class="terminal-back" data-terminal="back">返回调参</button>
  </div>
  <div class="terminal-panes">
    <section class="terminal-pane">
      <div class="terminal-pane-head">
        <span>发送 · 手动命令</span>
        <span class="terminal-pane-tools">
          <span class="terminal-count" data-terminal="sent">0 B</span>
          <button type="button" class="ghost" data-terminal="copy-send" disabled>复制</button>
          <button type="button" class="ghost" data-terminal="clear-send" disabled>清空</button>
        </span>
      </div>
      <div class="terminal-log" data-terminal="send-log" role="log" aria-label="手动发送"></div>
    </section>
    <section class="terminal-pane">
      <div class="terminal-pane-head">
        <span>接收 · 手动命令回执</span>
        <span class="terminal-pane-tools">
          <span class="terminal-count" data-terminal="received">0 B</span>
          <button type="button" class="ghost" data-terminal="copy-receive" disabled>复制</button>
          <button type="button" class="ghost" data-terminal="clear-receive" disabled>清空</button>
        </span>
      </div>
      <div class="terminal-log" data-terminal="receive-log" role="log" aria-label="手动命令回执"></div>
    </section>
  </div>
  <section class="terminal-system" data-terminal="system">
    <div class="terminal-pane-head terminal-system-head">
      <button type="button" class="terminal-system-toggle" data-terminal="system-toggle"
        aria-expanded="false">▸ 系统自动报文</button>
      <span class="terminal-pane-tools">
        <span class="terminal-count" data-terminal="system-count">0 B</span>
        <button type="button" class="ghost" data-terminal="copy-system" disabled>复制</button>
        <button type="button" class="ghost" data-terminal="clear-system" disabled>清空</button>
      </span>
    </div>
    <div class="terminal-log terminal-system-log" data-terminal="system-log"
      role="log" aria-label="系统自动报文" hidden></div>
  </section>
  <form class="terminal-send" data-terminal="form">
    <input type="text" data-terminal="text" autocomplete="off" spellcheck="false"
      placeholder="输入命令，回车发送" disabled>
    <button type="submit" class="primary" data-terminal="send" disabled>发送</button>
  </form>`;

export function mountTerminal(container, onBack) {
  container.innerHTML = MARKUP;
  const node = (name) => container.querySelector(`[data-terminal="${name}"]`);
  const state = node("state");
  const back = node("back");
  const sendLog = node("send-log");
  const receiveLog = node("receive-log");
  const systemLog = node("system-log");
  const systemToggle = node("system-toggle");
  const sentCount = node("sent");
  const receivedCount = node("received");
  const systemCount = node("system-count");
  const form = node("form");
  const field = node("text");
  const sendButton = node("send");
  const copySend = node("copy-send");
  const copyReceive = node("copy-receive");
  const copySystem = node("copy-system");
  const clearSend = node("clear-send");
  const clearReceive = node("clear-receive");
  const clearSystem = node("clear-system");

  let link;
  let received = 0;
  let sent = 0;
  let systemBytes = 0;
  /* 进入串口页时先把设备主动/残留回包归到系统栏；
   * 用户第一次手敲发送后才把无 pending 的回包算作"手动回执"。 */
  let manualMode = false;

  function updateCounts() {
    sentCount.textContent = sent + " B";
    receivedCount.textContent = received + " B";
    systemCount.textContent = systemBytes + " B";
  }

  function refreshTools() {
    const hasSend = sendLog.childElementCount > 0;
    const hasReceive = receiveLog.childElementCount > 0;
    const hasSystem = systemLog.childElementCount > 0;
    copySend.disabled = clearSend.disabled = !hasSend;
    copyReceive.disabled = clearReceive.disabled = !hasReceive;
    copySystem.disabled = clearSystem.disabled = !hasSystem;
  }

  function appendTo(pane, text, className) {
    const follow = pane.scrollHeight - pane.clientHeight - pane.scrollTop < 40;
    const span = document.createElement("span");
    if (className) span.className = className;
    span.textContent = text;
    pane.append(span);
    while (pane.childElementCount > 4000) pane.firstElementChild.remove();
    if (follow) pane.scrollTop = pane.scrollHeight;
    refreshTools();
  }

  function copy(pane, button) {
    const text = pane.textContent.replace(/\n+$/, "");
    if (!text) return;
    const done = (label) => {
      button.textContent = label;
      setTimeout(() => { button.textContent = "复制"; }, 1200);
    };
    navigator.clipboard.writeText(text).then(() => done("已复制"), () => done("复制失败"));
  }

  function showSystem(open) {
    systemLog.hidden = !open;
    systemToggle.setAttribute("aria-expanded", String(open));
    systemToggle.textContent = (open ? "▾ " : "▸ ") + "系统自动报文";
    if (open) systemLog.scrollTop = systemLog.scrollHeight;
  }

  function setLink(next) {
    link = next;
    state.textContent = next ? "已连接 · " + next.name : "未连接设备";
    state.dataset.open = String(Boolean(next));
    field.disabled = sendButton.disabled = !next;
    if (next) field.focus();
  }

  /* 收到设备上报。meta.system=true 的是调参页自己的轮询/控制回包，
   * 进底部系统栏；没有 pending ask 的回包才是手敲命令的回复。 */
  function write(text, meta = {}) {
    const bytes = encoder.encode(text).length + 2;
    if (meta.system || !manualMode) {
      systemBytes += bytes;
      updateCounts();
      appendTo(systemLog, text.replaceAll("\r", "") + "\n");
    } else {
      received += bytes;
      updateCounts();
      appendTo(receiveLog, text.replaceAll("\r", "") + "\n");
    }
  }

  async function send(event) {
    event.preventDefault();
    const text = field.value.trim();
    if (!link || !text) return;
    manualMode = true;
    appendTo(sendLog, text + "\n", "tx");
    /* 输入框不清空，方便连按回车重发或改一个字再发。
     * 行尾的 \r\n 由链路编解码补，这里只给正文。 */
    sent += encoder.encode(text + "\r\n").length;
    updateCounts();
    try {
      await link.send(text);
    } catch (error) {
      appendTo(sendLog, "写入失败：" + error.message + "\n", "error");
    }
  }

  form.addEventListener("submit", send);
  back.addEventListener("click", () => onBack?.());
  systemToggle.addEventListener("click", () => showSystem(systemLog.hidden));
  copySend.addEventListener("click", () => copy(sendLog, copySend));
  copyReceive.addEventListener("click", () => copy(receiveLog, copyReceive));
  copySystem.addEventListener("click", () => copy(systemLog, copySystem));
  clearSend.addEventListener("click", () => {
    sendLog.replaceChildren();
    sent = 0;
    updateCounts();
    refreshTools();
  });
  clearReceive.addEventListener("click", () => {
    receiveLog.replaceChildren();
    received = 0;
    updateCounts();
    refreshTools();
  });
  clearSystem.addEventListener("click", () => {
    systemLog.replaceChildren();
    systemBytes = 0;
    updateCounts();
    refreshTools();
  });

  updateCounts();
  refreshTools();
  showSystem(false);
  setLink(null);

  return {
    show(visible) {
      container.hidden = !visible;
      /* 切页后先回到系统模式；用户下一次手敲发送再开手动回执。 */
      manualMode = false;
      if (visible && link) field.focus();
    },
    setLink,
    write,
  };
}
