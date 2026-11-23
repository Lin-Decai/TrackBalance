/* 串口页：收发分左右窗格，原样显示，不解析协议，也不主动轮询。
 * 它不自己开串口，和调参页共用同一条链路。 */
const encoder = new TextEncoder();

const MARKUP = `
  <div class="terminal-bar">
    <span class="terminal-state" data-terminal="state">未连接设备</span>
    <button type="button" class="terminal-back" data-terminal="back">返回调参</button>
  </div>
  <div class="terminal-panes">
    <section class="terminal-pane">
      <div class="terminal-pane-head">
        <span>发送</span>
        <span class="terminal-pane-tools">
          <span class="terminal-count" data-terminal="sent">0 B</span>
          <button type="button" class="ghost" data-terminal="copy-send" disabled>复制</button>
          <button type="button" class="ghost" data-terminal="clear-send" disabled>清空</button>
        </span>
      </div>
      <div class="terminal-log" data-terminal="send-log" role="log" aria-label="已发送"></div>
    </section>
    <section class="terminal-pane">
      <div class="terminal-pane-head">
        <span>接收</span>
        <span class="terminal-pane-tools">
          <span class="terminal-count" data-terminal="received">0 B</span>
          <button type="button" class="ghost" data-terminal="copy-receive" disabled>复制</button>
          <button type="button" class="ghost" data-terminal="clear-receive" disabled>清空</button>
        </span>
      </div>
      <div class="terminal-log" data-terminal="receive-log" role="log" aria-label="已接收"></div>
    </section>
  </div>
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
  const sentCount = node("sent");
  const receivedCount = node("received");
  const form = node("form");
  const field = node("text");
  const sendButton = node("send");
  const copySend = node("copy-send");
  const copyReceive = node("copy-receive");
  const clearSend = node("clear-send");
  const clearReceive = node("clear-receive");

  let link;
  let received = 0;
  let sent = 0;

  function updateCounts() {
    sentCount.textContent = sent + " B";
    receivedCount.textContent = received + " B";
  }

  function refreshTools() {
    const hasSend = sendLog.childElementCount > 0;
    const hasReceive = receiveLog.childElementCount > 0;
    copySend.disabled = clearSend.disabled = !hasSend;
    copyReceive.disabled = clearReceive.disabled = !hasReceive;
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

  function setLink(next) {
    link = next;
    state.textContent = next ? "已连接 · " + next.name : "未连接设备";
    state.dataset.open = String(Boolean(next));
    field.disabled = sendButton.disabled = !next;
    if (next) field.focus();
  }

  /* 收到设备上报：链路已按行切好并去掉行尾，这里补回换行再显示。 */
  function write(text) {
    received += encoder.encode(text).length + 2;
    updateCounts();
    appendTo(receiveLog, text.replaceAll("\r", "") + "\n");
  }

  async function send(event) {
    event.preventDefault();
    const text = field.value.trim();
    if (!link || !text) return;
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
  copySend.addEventListener("click", () => copy(sendLog, copySend));
  copyReceive.addEventListener("click", () => copy(receiveLog, copyReceive));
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

  updateCounts();
  refreshTools();
  setLink(null);

  return {
    show(visible) {
      container.hidden = !visible;
      if (visible && link) field.focus();
    },
    setLink,
    write,
  };
}
