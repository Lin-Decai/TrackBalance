/* VG6328A 是经典蓝牙 SPP，Windows 里表现为一个已配对的 COM 口。 */
const vg6328a = {
  serial: { baudRate: 115200 },
};

export const fields = (line) => Object.fromEntries(
  [...line.matchAll(/(?:^| )([A-Z][A-Z0-9_]*)=(\S+)/g)].map(([, key, value]) => [key, value]),
);
const number = (text) => /^[-+]?(?:\d+\.?\d*|\.\d+)(?:e[-+]?\d+)?$/i.test(text) ? Number(text) : NaN;
const uint = (text) => /^\d+$/.test(text) && Number(text) <= 0xffffffff ? Number(text) : NaN;
export const help = (line) => line.startsWith("HELP: GET|");
export const advertised = (line, command) => line.slice(6).split("|").includes(command);

function parsePid(line) {
  const data = fields(line);
  const tick = uint(data.T);
  const valid = uint(data.V);
  if (!Number.isFinite(tick) || !Number.isFinite(valid) || valid > 7) throw new Error("PID 回执不完整。");
  const points = {};
  const charts = ["angle", "speed", "steering"];
  ["A", "S", "D"].forEach((key, index) => {
    if (!(valid & (1 << index))) return;
    const [target, actual, extra] = (data[key] ?? "").split(",").map(number);
    const controlTick = (index === 0 ? data.AT : data.ST) ?? data.T;
    const at = uint(controlTick);
    if (extra !== undefined || ![target, actual, at].every(Number.isFinite) || ((tick - at) >>> 0) > 0x7fffffff) {
      throw new Error("PID 回执的数值或时间无效。");
    }
    points[charts[index]] = { target, actual, tick: at };
  });
  return { tick, points };
}

async function readPid({ ask }) {
  const reply = await ask("PID", (line) =>
    /^(PID |ERR PID )/.test(line) || line === "ERR unknown 'PID'" || help(line) ? line : undefined, 500);
  if (reply.startsWith("PID ")) return parsePid(reply);
  if (reply === "ERR unknown 'PID'" || (help(reply) && !advertised(reply, "PID"))) return null;
  throw new Error("本次 PID 回执未确认，正在重试。");
}

export const withoutComments = (text) => text.replace(/\/\*[\s\S]*?\*\/|\/\/[^\r\n]*/g,
  (comment) => comment.replace(/[^\r\n]/g, " "));

export function literal(source, field, integer) {
  let text = (source ?? "").trim();
  while (text.startsWith("(") && text.endsWith(")")) text = text.slice(1, -1).trim();
  text = text.replace(integer ? /[ul]+$/i : /[ufl]+$/i, "");
  const special = /^([+-]?)(0x[0-9a-f]+|0[0-7]+)$/i.exec(text);
  const value = special
    ? (special[1] === "-" ? -1 : 1) * parseInt(special[2], /x/i.test(special[2]) ? 16 : 8)
    : number(text);
  if (!Number.isFinite(value) || (integer && (!Number.isInteger(value) || value < -2147483648 || value > 2147483647))) {
    throw new Error(field + " 需要填写有效数值。");
  }
  return value;
}

export function expect({ ask }, command, expected, prefix = false) {
  return ask(command, (line) => {
    if (line.startsWith("ERR ")) throw new Error(line);
    if (prefix ? line.startsWith(expected) : line === expected) return line;
  });
}

export const carDefaults = {
  transports: vg6328a,
  sample: readPid,
  command: (api, text) => api.send(text),
};
