/* 串口视图：收发原样显示，不解析协议，也不主动轮询。
 * 走 lib/transport.mjs 的 Web Serial 通道，和调参连的是同一个 COM 口，
 * 所以两边不能同时开着串口，离开这个视图时会自动断开。 */
import { connectDevice } from "./transport.mjs";

const encoder = new TextEncoder();

const MARKUP = `
  <div class="terminal-bar">
    <button type="button" data-terminal="connect">打开串口</button>
    <label>波特率
      <select data-terminal="baud">
        <option>115200</option>
        <option>57600</option>
        <option>38400</option>
        <option>19200</option>
        <option>9600</option>
      </select>
    </label>
    <span class="terminal-state" data-terminal="state">未连接</span>
    <span class="terminal-count" data-terminal="count"></span>
  </div>
  <div class="terminal-log" data-terminal="log" role="log"></div>
  <form class="terminal-send" data-terminal="form">
    <input type="text" data-terminal="text" autocomplete="off" spellcheck="false" placeholder="输入命令，回车发送">
    <label><input type="checkbox" data-terminal="newline" checked> 发送回车换行</label>
    <button type="submit">发送</button>
    <button type="button" data-terminal="clear">清空</button>
  </form>`;

/* 收到什么就显示什么：按字节流解码，不按行切。 */
const codec = {
  encode: (text) => encoder.encode(text),
  decoder(emit) {
    const decoder = new TextDecoder();
    return (bytes) => {
      const text = decoder.decode(bytes, { stream: true });
      if (text) emit(text);
    };
  },
};

export function mountTerminal(container) {
  container.innerHTML = MARKUP;
  const node = (name) => container.querySelector(`[data-terminal="${name}"]`);
  const log = node("log");
  const state = node("state");
  const count = node("count");
  const connectButton = node("connect");
  const baud = node("baud");
  const form = node("form");
  const field = node("text");
  const newline = node("newline");

  let wire;
  let received = 0;
  let sent = 0;
  let lineStart = true;

  function setState(text, open) {
    state.textContent = text;
    state.dataset.open = String(open);
    connectButton.textContent = open ? "关闭串口" : "打开串口";
    baud.disabled = open;
  }

  function updateCount() {
    count.textContent = "收 " + received + " B · 发 " + sent + " B";
  }

  function append(text, className) {
    if (!text) return;
    const follow = log.scrollHeight - log.clientHeight - log.scrollTop < 40;
    const span = document.createElement("span");
    if (className) span.className = className;
    span.textContent = text;
    log.append(span);
    lineStart = text.endsWith("\n");
    while (log.childElementCount > 4000) log.firstElementChild.remove();
    if (follow) log.scrollTop = log.scrollHeight;
  }

  function onReceive(text) {
    received += encoder.encode(text).length;
    updateCount();
    /* \r 在 pre-wrap 里会另起一行，显示前去掉。 */
    append(text.replaceAll("\r", ""));
  }

  async function closePort() {
    const closing = wire;
    if (!closing) return;
    wire = undefined;
    await closing.close().catch(() => {});
    setState("未连接", false);
  }

  async function toggle() {
    if (wire) {
      await closePort();
      return;
    }
    connectButton.disabled = true;
    setState("正在打开…", false);
    try {
      wire = await connectDevice("serial", { baudRate: Number(baud.value) }, codec, {
        onReceive,
        onSend: () => {},
        onLost: (reason) => {
          wire = undefined;
          setState(reason, false);
        },
      });
      setState(wire.name + " · " + baud.value, true);
      field.focus();
    } catch (error) {
      /* requestPort 被取消时是 NotFoundError，其余多半是口被另一个连接占着。 */
      setState(error.name === "NotFoundError"
        ? "未选择串口"
        : error.message + "（调参页可能还连着同一个串口，先在那边断开）", false);
    } finally {
      connectButton.disabled = false;
    }
  }

  async function send(event) {
    event.preventDefault();
    const text = field.value.trim();
    if (!wire || !text) return;
    const payload = text + (newline.checked ? "\r\n" : "");
    if (!lineStart) append("\n");
    append("→ " + text + "\n", "tx");
    field.value = "";
    sent += encoder.encode(payload).length;
    updateCount();
    try {
      await wire.send(payload);
    } catch (error) {
      append("写入失败：" + error.message + "\n", "error");
    }
  }

  connectButton.addEventListener("click", toggle);
  form.addEventListener("submit", send);
  node("clear").addEventListener("click", () => {
    log.replaceChildren();
    lineStart = true;
    received = 0;
    sent = 0;
    updateCount();
    field.focus();
  });

  updateCount();

  return {
    show(visible) {
      container.hidden = !visible;
      if (visible) field.focus();
      else void closePort();
    },
  };
}
