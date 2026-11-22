/* 串口视图：收发分左右两个窗格，原样显示，不解析协议，也不主动轮询。
 * 它不自己开串口，用的是调参那套连接——两个视图共用一条链路，不用来回断开重连。 */
const encoder = new TextEncoder();

const MARKUP = `
  <div class="terminal-bar">
    <span class="terminal-state" data-terminal="state">未连接</span>
  </div>
  <div class="terminal-panes">
    <section class="terminal-pane">
      <div class="terminal-pane-head"><span>发送</span><span class="terminal-count" data-terminal="sent">0 B</span></div>
      <div class="terminal-log" data-terminal="send-log" role="log" aria-label="已发送"></div>
    </section>
    <section class="terminal-pane">
      <div class="terminal-pane-head"><span>接收</span><span class="terminal-count" data-terminal="received">0 B</span></div>
      <div class="terminal-log" data-terminal="receive-log" role="log" aria-label="已接收"></div>
    </section>
  </div>
  <form class="terminal-send" data-terminal="form">
    <input type="text" data-terminal="text" autocomplete="off" spellcheck="false"
      placeholder="输入命令，回车发送" disabled>
    <button type="submit" data-terminal="send" disabled>发送</button>
    <button type="button" data-terminal="clear">清空</button>
  </form>`;

export function mountTerminal(container) {
  container.innerHTML = MARKUP;
  const node = (name) => container.querySelector(`[data-terminal="${name}"]`);
  const state = node("state");
  const sendLog = node("send-log");
  const receiveLog = node("receive-log");
  const sentCount = node("sent");
  const receivedCount = node("received");
  const form = node("form");
  const field = node("text");
  const sendButton = node("send");

  /* link 由调参那边给：{ name, send(text) }，断开时是 null。 */
  let link;
  let received = 0;
  let sent = 0;

  function updateCounts() {
    sentCount.textContent = sent + " B";
    receivedCount.textContent = received + " B";
  }

  function appendTo(pane, text, className) {
    const follow = pane.scrollHeight - pane.clientHeight - pane.scrollTop < 40;
    const span = document.createElement("span");
    if (className) span.className = className;
    span.textContent = text;
    pane.append(span);
    while (pane.childElementCount > 4000) pane.firstElementChild.remove();
    if (follow) pane.scrollTop = pane.scrollHeight;
  }

  function setLink(next) {
    link = next;
    state.textContent = next ? "已连接 · " + next.name : "未连接，先在「调参」连接设备";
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
    field.value = "";
    /* 行尾的 \r\n 由链路的编解码补，这里只给正文。 */
    sent += encoder.encode(text + "\r\n").length;
    updateCounts();
    try {
      await link.send(text);
    } catch (error) {
      appendTo(sendLog, "写入失败：" + error.message + "\n", "error");
    }
  }

  form.addEventListener("submit", send);
  node("clear").addEventListener("click", () => {
    sendLog.replaceChildren();
    receiveLog.replaceChildren();
    received = 0;
    sent = 0;
    updateCounts();
    field.focus();
  });

  updateCounts();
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
