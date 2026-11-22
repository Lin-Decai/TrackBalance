/* BalanceCar 自平衡循迹小车。文本命令表见 App/comm.c，
 * 参数默认值见 App/param.c 与 App/line_track.c。 */
import { loops as trackLoops, smoothed as trackSmoothed } from "./track.mjs";

/* ---- 协议 ---------------------------------------------------------------- */

/* STATUS / MAP 回执是平铺的 KEY=VALUE，空格分隔。 */
const fields = (line) => Object.fromEntries(
  [...line.matchAll(/(?:^| )([A-Z][A-Z0-9_]*)=(\S+)/g)].map(([, key, value]) => [key, value]));
const number = (text) => /^[-+]?(?:\d+\.?\d*|\.\d+)(?:e[-+]?\d+)?$/i.test(text) ? Number(text) : NaN;
const uint = (text) => /^\d+$/.test(text) && Number(text) <= 0xffffffff ? Number(text) : NaN;

/* 编码器比例，与 App/param.c 的 M_CPM 一致。
 * 手推 650mm 实测 2199 计数 -> 3.38，取 3.41。 */
const COUNTS_PER_MM = 3.41;

const askLine = (api, command, prefix, timeout) => api.ask(command, (line) => {
  if (line.startsWith("ERR ")) throw new Error(line);
  if (line.startsWith(prefix)) return line;
}, timeout);

/* 发命令并核对回执。prefix 为 true 时只要求前缀相同。 */
function expect(api, command, expected, prefix = false) {
  return api.ask(command, (line) => {
    if (line.startsWith("ERR ")) throw new Error(line);
    if (prefix ? line.startsWith(expected) : line === expected) return line;
  });
}

/* ---- 采样 ---------------------------------------------------------------- */

/* PID 回执：T 是回执时刻，V 是各环是否已计算的位图，
 * A / S / D 依次为角度环、速度环、转向环的目标与实测，AT / ST 是对应控制时刻。 */
function parsePid(line) {
  const data = fields(line);
  const tick = uint(data.T);
  const valid = uint(data.V);
  if (!Number.isFinite(tick) || !Number.isFinite(valid) || valid > 7) throw new Error("PID 回执不完整。");
  const points = {};
  ["angle", "speed", "steering"].forEach((id, index) => {
    if (!(valid & (1 << index))) return;
    const [target, actual, extra] = (data["ASD"[index]] ?? "").split(",").map(number);
    const at = uint((index === 0 ? data.AT : data.ST) ?? data.T);
    if (extra !== undefined || ![target, actual, at].every(Number.isFinite) ||
        ((tick - at) >>> 0) > 0x7fffffff) {
      throw new Error("PID 回执的数值或时间无效。");
    }
    points[id] = { target, actual, tick: at };
  });
  return { tick, points };
}

const readPid = async (api) => parsePid(await askLine(api, "PID", "PID ", 500));

/* ---- 状态 ---------------------------------------------------------------- */

const MODE_REPLY = { 0: "OK MODE 0 sensor", 1: "OK MODE 1 map open", 2: "OK MODE 2 map+photo" };
const MODE_LABEL = { 0: "光电循迹", 1: "地图开环", 2: "地图 + 光电" };
const RUN_LABEL = { 0: "关闭", 1: "起步", 2: "循迹中", 3: "停止" };
/* 环岛状态：环内是故意不看光电的，所以 STA=1（丢线）是正常的，
 * 显示"丢线"会让人误以为没进环。RG 非 0 时用这里的文字替代。 */
const RING_TEXT = { 1: "（环岛进场）", 2: "（环岛冷却）", 3: "（环岛中）" };
const runTextOf = (line) => {
  const ring = RING_TEXT[Number(line.RG)];
  if (ring) return ring;
  return (RUN_TEXT[Number(line.RUN)] ?? String(line.RUN)) +
    (line.STA === "1" ? "（丢线）" : "");
};
/* 顶部实时读数用更直白的说法：地图模式下"循迹中"容易误解。 */
const RUN_TEXT = { 0: "已停车", 1: "起步中", 2: "行驶中", 3: "停车中" };
const WHY_LABEL = { 0: "—", 1: "手动停止", 2: "倾角超限", 3: "IMU 失联", 4: "电机堵转" };

async function readStatus(api) {
  const line = fields(await askLine(api, "STATUS", "STATUS "));
  const map = fields(await askLine(api, "MAP", "MAP "));
  const enabled = line.EN === "1";
  const run = Number(line.RUN);
  const mode = Number(map.MODE);
  const values = {
    leftMotor: Number(line.PL),
    rightMotor: Number(line.PR),
    linePos: Number(line.POS),
    mapX: Number(map.X) / 1000,
    mapY: Number(map.Y) / 1000,
    mapMode: mode,
    /* 方向是界面状态，不来自固件；每次状态刷新都回填，
     * 避免重连后按钮显示的方向和真正发 MPOS 的方向不一致。 */
    direction: clockwise ? 1 : 0,
    /* 合并后的平衡/发车开关和实时读数都靠这些值回填。
     * runOn 包含起步/停车斜坡，避免切换模式时车还在动。 */
    balanceOn: enabled,
    runOn: run !== 0,
    runState: run,
    pitchText: line.P + "°",
    balanceText: enabled ? "已开启" : "已关闭",
    runText: runTextOf(line),
    modeText: MODE_LABEL[mode] ?? String(map.MODE),
    photoText: "0x" + line.B + " · 偏差 " + line.POS,
  };

  /* 赛道页的实时可视化：车速、累计距离、所在路段。
   * 路段按推算位姿找最近的线段，再用预计算好的分类（直道/缓弯/90°弯/锯齿段/十字路口）。 */
  {
    const avgCounts = (Number(line.SL) + Number(line.SR)) / 2;
    const info = segmentInfo(Number(map.X), Number(map.Y));
    values.speedText = Number.isFinite(avgCounts)
      ? Math.round(avgCounts * 100 / COUNTS_PER_MM) + " mm/s" : "—";
    values.odoText = Number.isFinite(Number(map.ODO))
      ? (Number(map.ODO) / 1000).toFixed(2) + " m" : "—";
    values.segmentText = info
      ? info.loop + " · 第 " + info.index + " 段 · " + info.kind : "—";
  }
  /* 循迹基础速度没有单条读回命令：LP 按 150 字节分成多行，只认带 L_BASE 的那一行。 */
  if (!api.memory.lineBase) {
    try {
      const text = await api.ask("LINE P", (reply) =>
        (reply.startsWith("LP ") && reply.includes("L_BASE=") ? reply : undefined), 300);
      const base = Number(fields(text).L_BASE);
      if (Number.isFinite(base)) values.lineBase = base;
    } catch {
      api.signal.throwIfAborted();
    }
    api.memory.lineBase = true;
  }
  return {
    running: enabled || run !== 0,
    values,
    rows: [
      ["平衡", enabled ? "已开启" : "已停止"],
      ["运行", runTextOf(line)],
      ["运行模式", MODE_LABEL[mode] ?? map.MODE],
      ["倾角", line.P + "°"],
      ["轮速", line.SL + " / " + line.SR + " 计数/10ms"],
      ["光电", "0x" + line.B + " · 偏差 " + line.POS],
      ["地图", map.RDY === "1"
        ? "路径 " + map.N + " 点 · 前视 " + map.WP + (map.FIN === "1" ? " · 已走完" : "")
        : "无路径"],
      ["推算位姿", "(" + map.X + ", " + map.Y + ") mm · " + map.HD + "°"],
      ["里程", map.ODO + " mm"],
      /* 地图控制器真正在用的量：转向、目标速度、曲率、前视距离。
       * 车"该拐不拐"时看这一行就知道是没算出来，还是算出来了没执行。 */
      ["地图输出", "转向 " + map.ST + " · 速度 " + map.SP +
        " · 曲率 " + map.K],
      ["前视点", "第 " + map.WP + " 段 · " +
        (Number.isFinite(Math.sqrt(Number(map.DS))) ? Math.round(Math.sqrt(Number(map.DS))) : "—") +
        " mm · " + (map.SRV === "1" ? "反向" : "正向") + " · " + (map.RUN === "1" ? "已发车" : "未发车")],
      ["方向检查", map.BLK === "1"
        ? "⚠ 车头与路径方向不符，已停止驱动（重新摆位后重新点赛道图）" : "正常"],
      ["电机", line.PL + " / " + line.PR + " %"],
      ["停机原因", WHY_LABEL[line.WHY] ?? line.WHY],
    ],
  };
}

/* ---- 参数下发 ------------------------------------------------------------ */

/* 只登记固件 SET 认得的参数；其余字段（输出限幅等）由固件默认值管。 */
const balanceKeys = {
  angle_kp: "A_KP", angle_ki: "A_KI", angle_kd: "A_KD",
  angle_integral_max: "A_IMAX", angle_out_offset: "A_OFFSET", angle_out_soft_zone: "A_SOFT",
  speed_kp: "S_KP", speed_ki: "S_KI", speed_kd: "S_KD", speed_integral_max: "S_IMAX",
  turn_kp: "TURN", turn_ki: "T_KI", turn_kd: "T_KD",
  fall_angle_deg: "FALL", pitch_zero_deg: "PZERO", pitch_sign: "PSIGN", pitch_axis: "PAXIS",
  map_cpm: "M_CPM", map_track_mm: "M_TRACK", map_ld_mm: "M_LD",
  map_kff: "M_KFF", map_kpos: "M_KPOS", map_speed: "M_SPEED",
  map_oscale: "M_OSCALE", map_kyaw: "M_KYAW",
  /* 环岛参数：之前没登记，「下发配置」不会刷它们，只能一条条 SET */
  ring_speed: "R_SPEED", ring_radius_mm: "R_RADIUS", ring_speed_k: "R_SK",
  ring_cool_ms: "R_COOL", ring_timeout_ms: "R_TMO", ring_straight_ms: "R_STRAIGHT",
  ring_delay_ms: "R_DELAY",
};
const trackingKeys = {
  kp: "L_KP", kd: "L_KD", kd_yaw: "L_KDYAW", pos_alpha: "L_POSA", d_alpha: "L_DA", pos_dead: "L_DEAD",
  steer_max: "L_STEERMAX", steer_ramp: "L_RAMP",
  speed_base: "L_BASE", speed_straight: "L_STRAIGHT", straight_ms: "L_STRAIGHTMS",
  lost_ms: "L_LOSTMS", search_steer: "L_SEARCH", search_timeout_ms: "L_SEARCHMS",
  flip_sharp_deg: "L_FLIPSHARP", flip_gentle_deg: "L_FLIPGENTLE",
  sharp_cancel_ms: "L_SHARPCANCEL",
  start_ramp_ms: "L_STARTMS", stop_ramp_ms: "L_STOPMS",
};

const withoutComments = (text) => text.replace(/\/\*[\s\S]*?\*\/|\/\/[^\r\n]*/g,
  (comment) => comment.replace(/[^\r\n]/g, " "));

function literal(source, field) {
  let text = (source ?? "").trim();
  while (text.startsWith("(") && text.endsWith(")")) text = text.slice(1, -1).trim();
  text = text.replace(/[ufl]+$/i, "");
  const special = /^([+-]?)(0x[0-9a-f]+|0[0-7]+)$/i.exec(text);
  const value = special
    ? (special[1] === "-" ? -1 : 1) * parseInt(special[2], /x/i.test(special[2]) ? 16 : 8)
    : number(text);
  if (!Number.isFinite(value)) throw new Error(field + " 需要填写有效数值。");
  return value;
}

function setCommands(text, struct, keys) {
  const source = withoutComments(text);
  return Object.entries(keys).map(([field, key]) => {
    const match = source.match(new RegExp("^\\s*" + struct + "\\." + field + "\\s*=\\s*([^;]+);", "m"));
    return "SET " + key + " " + literal(match?.[1], field);
  });
}

async function applyConfig(api) {
  const data = await api.sources();
  const commands = [...setCommands(data.params, "g_params", balanceKeys),
    ...setCommands(data.tracking, "s_p", trackingKeys)];
  let applied = 0;
  try {
    for (const command of commands) {
      api.progress("正在下发配置 " + (applied + 1) + " / " + commands.length);
      await expect(api, command, "OK SET");
      applied++;
      const [, key, value] = command.split(" ");
      if (key === "L_BASE") api.publish({ lineBase: Number(value) });
    }
  } catch (error) {
    if (error.name === "AbortError") throw error;
    throw new Error("已确认 " + applied + " 项。 " + error.message);
  }
  return "已确认 " + applied + " 项配置。";
}

/* ---- 操作 ---------------------------------------------------------------- */

async function setMode(api, mode) {
  const reply = await expect(api, "MODE " + mode, MODE_REPLY[mode]);
  api.publish({ mapMode: mode });
  return reply;
}

/* STOP 现在能独立停住地图模式（固件的 Map_RunStop），不需要先退回光电，
 * 所以不再发 MODE 0 —— 否则停完车选中的模式就丢了，下次还得重选。 */
async function stopRun(api) {
  /* 停车是安全操作：直接下发，不等回执。
   * 原来 await expect(...) 要等 OK STOP，链路一忙就卡住 ——
   * 按钮一直显示"待确认"，车却还在跑，这是不能接受的。 */
  api.send("STOP");
  return { message: "已发送停车，平衡保持（请确认车已停住）。" };
}

/* 命令成功后立即回填开关状态，不必等下一轮 STATUS：
 * 急停后如果界面还显示"行驶中"，下一次点按会按旧状态发错命令。 */
async function setBalance(api, on) {
  await expect(api, on ? "ENABLE" : "DISABLE", on ? "OK ENABLE" : "OK DISABLE");
  api.publish(on ? { balanceOn: true } : { balanceOn: false, runOn: false });
  return { message: on ? "平衡已开启。" : "平衡已关闭，电机已停。" };
}

async function startRun(api) {
  await expect(api, "START", "OK START");
  api.publish({ balanceOn: true, runOn: true });
  return { message: "已发车，正在软起步。", started: true };
}

async function emergencyStop(api) {
  await expect(api, "ESTOP", "OK ESTOP ", true);
  api.publish({ balanceOn: false, runOn: false });
  return { message: "急停：电机已断电，平衡已退出。" };
}

/* SET 只回 OK SET 不回数值，用下发的值当滑块的确认值。 */
async function setLineBase(api, value) {
  await expect(api, "SET L_BASE " + value, "OK SET");
  return value;
}

/* ---- 赛道起点 ------------------------------------------------------------ */

/* 「顺时针」开关的时刻状态。放在模块变量里而不是 api.values：
 * api.values 会被状态轮询反复写入，开关这类"纯界面状态"容易被冲掉。 */
let clockwise = false;

/* 有向面积 > 0 是逆时针。三条环线统一成逆时针后，「顺时针」只改朝向的正负。 */
const area = (points) => points.reduce((sum, [x, y], index) => {
  const [nextX, nextY] = points[(index + 1) % points.length];
  return sum + (x * nextY - nextX * y);
}, 0) / 2;
const ccw = (loop) => (area(loop.points) > 0 ? loop : { ...loop, points: [...loop.points].reverse() });
const loops = trackLoops.map(ccw);
/* 平滑后的中心线（固件实际用的那条），只在图上用浅灰叠一层，不可点选 */
const smoothedLoops = trackSmoothed.map(ccw);

/* ---- 路段分类 ------------------------------------------------------------ */

/* 十字路口：两条环线在这里交汇。坐标取自 track.mjs 的 J1 / J2。 */
const JUNCTIONS = [[1.414, 2.134], [2.566, 1.510]];
const JUNCTION_TOLERANCE = 0.06;

/* 单个节点的转角（度，正=左转）。首尾重合的闭环按 modulo 取邻点。 */
function turnAt(points, index) {
  const n = points.length - 1;
  const a = points[((index - 1) % n + n) % n];
  const b = points[index % n];
  const c = points[(index + 1) % n];
  const d1 = Math.atan2(b[1] - a[1], b[0] - a[0]);
  const d2 = Math.atan2(c[1] - b[1], c[0] - b[0]);
  return (d2 - d1) * 180 / Math.PI;
}

const wrapDegree = (deg) => ((deg + 540) % 360) - 180;
const segmentLength = (a, b) => Math.hypot(b[0] - a[0], b[1] - a[1]);

/* 锯齿段：连续至少 3 个节点的转角符号交替、幅度 35~110 度、段长都小于 0.32m。
 * 主环上有两处（节点 3-6、21-24）。 */
function zigzagNodes(points) {
  const n = points.length - 1;
  const turns = Array.from({ length: n }, (_, k) => wrapDegree(turnAt(points, k)));
  const lengths = Array.from({ length: n }, (_, k) =>
    segmentLength(points[k], points[(k + 1) % n]));
  const sharp = turns.map((t, k) =>
    Math.abs(t) >= 35 && Math.abs(t) <= 110 && lengths[k] <= 0.32);
  const flagged = new Set();
  let i = 0;
  while (i < n) {
    let run = 1;
    while (i + run < n && sharp[i + run] && sharp[i + run - 1] &&
           Math.sign(turns[i + run]) !== Math.sign(turns[i + run - 1])) {
      run++;
    }
    if (run >= 3) {
      for (let k = 0; k < run; k++) flagged.add(i + k);
      i += run;
    } else {
      i++;
    }
  }
  return flagged;
}

/* 段 i（点 i -> 点 i+1）的标签：用该段自身长度 + 两端节点的转角判断。 */
function classifyLoop(points) {
  const n = points.length - 1;
  const zigzag = zigzagNodes(points);
  const turn = Array.from({ length: n }, (_, i) => wrapDegree(turnAt(points, i)));
  return Array.from({ length: n }, (_, i) => {
    const a = points[i];
    const b = points[(i + 1) % n];
    const length = segmentLength(a, b);
    const nearJunction = JUNCTIONS.some(([jx, jy]) =>
      Math.hypot(a[0] - jx, a[1] - jy) < JUNCTION_TOLERANCE ||
      Math.hypot(b[0] - jx, b[1] - jy) < JUNCTION_TOLERANCE);
    if (zigzag.has(i) || zigzag.has((i + 1) % n)) return "锯齿段";
    if (nearJunction) return "十字路口";
    if (length >= 0.45) return "直道";
    const sharpest = Math.max(Math.abs(turn[i]), Math.abs(turn[(i + 1) % n]));
    if (sharpest >= 60) return "90°弯";
    if (sharpest >= 30) return "缓弯";
    return "直道";
  });
}

const loopSegments = loops.map((loop) => ({
  label: loop.label,
  points: loop.points,
  kinds: classifyLoop(loop.points),
}));

/* 按推算位姿找最近的一段，返回 {loop, kind, index, distance}。 */
function segmentInfo(xmm, ymm) {
  const x = xmm / 1000;
  const y = ymm / 1000;
  let best = null;
  for (const loop of loopSegments) {
    for (let i = 0; i + 1 < loop.points.length; i++) {
      const [ax, ay] = loop.points[i];
      const [bx, by] = loop.points[i + 1];
      const dx = bx - ax;
      const dy = by - ay;
      const f = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy || 1)));
      const distance = Math.hypot(x - ax - f * dx, y - ay - f * dy);
      if (!best || distance < best.distance) best = { loop: loop.label, kind: loop.kinds[i], index: i, distance };
    }
  }
  return best;
}

/* 点中的坐标落在哪一段上，返回线段起点的下标。 */
function segmentAt(points, x, y) {
  let best = 0;
  let shortest = Infinity;
  for (let index = 0; index + 1 < points.length; index++) {
    const [ax, ay] = points[index];
    const [bx, by] = points[index + 1];
    const dx = bx - ax;
    const dy = by - ay;
    const fraction = Math.max(0, Math.min(1,
      ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy || 1)));
    const distance = Math.hypot(x - ax - fraction * dx, y - ay - fraction * dy);
    if (distance < shortest) {
      shortest = distance;
      best = index;
    }
  }
  return best;
}

/* 点一下中心线就把车摆到那里：位置取点中的点，朝向取所在线段的方向。
 * MPOS 的朝向单位是 0.1°，位置单位是 mm。 */
async function setPose(api, { x, y, points }) {
  const index = segmentAt(points, x, y);
  const [ax, ay] = points[index];
  const [bx, by] = points[index + 1];
  const sign = clockwise ? -1 : 1;
  const deg = (Math.atan2((by - ay) * sign, (bx - ax) * sign) * 180 / Math.PI + 360) % 360;
  const xmm = Math.round(x * 1000);
  const ymm = Math.round(y * 1000);
  /* 第 4 个参数是环绕方向：0 = 顺着点序（逆时针），1 = 逆着点序（顺时针）。
   * 直接告诉固件，不再让它靠车头朝向猜 —— 之前这里猜错过。 */
  await expect(api, "MPOS " + xmm + " " + ymm + " " + (Math.round(deg * 10) % 3600) +
    " " + (clockwise ? 1 : 0), "OK MPOS");
  api.publish({ mapX: x, mapY: y });
  return "起点 (" + xmm + ", " + ymm + ") mm · " + deg.toFixed(1) + "° · " +
    (clockwise ? "顺时针" : "逆时针");
}

/* ---- 适配器 -------------------------------------------------------------- */

export const balance = {
  label: "BalanceCar",
  transports: { serial: { baudRate: 115200 } },
  files: { params: "../../App/param.c", tracking: "../../App/line_track.c" },
  channels: {
    angle: { label: "角度环", unit: "°" },
    speed: { label: "速度环", unit: "计数/10ms" },
    steering: { label: "转向环", unit: "计数/10ms" },
  },
  sample: readPid,
  status: readStatus,
  /* 主区顶部那句“现在该做什么”。不写说明书，按设备真实状态给下一步。 */
  guidance(values = {}) {
    const mode = values.modeText ?? "循迹";
    if (values.runOn) {
      return "行驶中 · " + mode + (values.speedText ? " · 车速 " + values.speedText : "") +
        "。点「停车」软停并保持直立，或点顶栏「急停」立即断电。";
    }
    if (values.balanceOn) {
      return "平衡已开启。点「发车」开始" + mode + "；点「关闭平衡」退出。";
    }
    return "尚未开启平衡。点「开启平衡」扶正车辆；「发车」会自动开启平衡并起步。";
  },
  command: (api, text) => api.send(text),
  panels: [
    {
      /* 顶栏只保留急停：滚到哪一页都按得到。 */
      label: "安全", position: "topbar", modules: {
        estop: {
          label: "急停", stop: true, variant: "critical",
          title: "立即断开电机并退出平衡，车会倒下；仅用于危险时刻",
          run: emergencyStop,
        },
      },
    },
    {
      label: "运行控制", position: "sidebar", columns: 2, modules: {
        /* 一对动作合成一个带状态的开关：
         * 开启平衡 <-> 关闭平衡，发车 <-> 停车。 */
        balance: {
          type: "toggle", label: "开启平衡", bind: "balanceOn",
          enabledWhen: (v) => !v.runOn,
          labelOf: (v) => (v ? "关闭平衡" : "开启平衡"),
          title: "使能或退出平衡环；关闭会立即停电机，车会倒下",
          motion: true,
          run: setBalance,
        },
        run: {
          type: "toggle", label: "发车", bind: "runOn",
          primaryWhen: (v) => !v,
          stopWhen: (v) => Boolean(v),
          labelOf: (v) => (v ? "停车" : "发车"),
          title: "发车会自动开启平衡；停车只退出循迹，平衡仍保持",
          motion: true,
          record: (result) => Boolean(result?.started),
          run: (api, on) => on ? startRun(api) : stopRun(api),
        },
        note: {
          type: "note", wide: true,
          text: "发车会自动开启平衡；停车只退循迹，平衡仍保持。",
        },
      },
    },
    {
      label: "运行模式", position: "sidebar", columns: 3, modules: {
        /* 三个按钮是单选组：共用 mapMode 这个值，各自决定是否高亮。
         * MODE 只切换"循迹来源"，不会让车动。 */
        sensor: {
          label: "光电", bind: "mapMode", selectedWhen: (v) => (v ?? 0) === 0,
          enabledWhen: (v) => !v.runOn, title: "五路光电循迹",
          run: (api) => setMode(api, 0),
        },
        mapOpen: {
          label: "地图", bind: "mapMode", selectedWhen: (v) => v === 1,
          enabledWhen: (v) => !v.runOn, title: "按赛道地图开环行驶",
          run: (api) => setMode(api, 1),
        },
        hybrid: {
          label: "混合", bind: "mapMode", selectedWhen: (v) => v === 2,
          enabledWhen: (v) => !v.runOn, title: "地图 + 光电修正",
          run: (api) => setMode(api, 2),
        },
        note: {
          type: "note", wide: true,
          text: "只切换循迹来源，不会让车动；行驶中需先停车。",
        },
      },
    },
    {
      label: "标定", position: "sidebar", columns: 2, modules: {
        zero: {
          label: "零点标定", enabledWhen: (v) => !v.balanceOn && !v.runOn,
          title: "关闭平衡且静止时，把当前姿态设为 0°",
          run: (api) => expect(api, "ZERO", "OK ZERO"),
        },
        gyro: {
          label: "陀螺校准", enabledWhen: (v) => !v.balanceOn && !v.runOn,
          title: "关闭平衡后保持静止约 1 秒，重新估计陀螺零偏",
          run: (api) => expect(api, "CALGYRO", "OK CALGYRO ", true),
        },
        note: {
          type: "note", wide: true,
          text: "标定前需关闭平衡；陀螺校准要保持静止约 1 秒。",
        },
      },
    },
    {
      label: "参数", position: "sidebar", columns: 2, modules: {
        save: {
          label: "保存参数", enabledWhen: (v) => !v.balanceOn && !v.runOn,
          title: "把当前运行参数写入 Flash，需先关闭平衡",
          run: (api) => expect(api, "SAVE", "OK SAVE"),
        },
        config: {
          label: "下发配置", enabledWhen: (v) => !v.balanceOn && !v.runOn,
          title: "读取 param.c / line_track.c，逐条 SET 到运行内存",
          run: applyConfig,
        },
        note: {
          type: "note", wide: true,
          text: "下发只改运行内存；要掉电保存再点「保存参数」。",
        },
      },
    },
    {
      label: "平衡调参",
      description: "角度、速度、转向三环的目标与实测。点右上「开始采集」后，曲线才写入时间轴。",
      columns: 4, modules: {
        pitch: { type: "value", label: "倾角", source: "pitchText" },
        balanceState: { type: "value", label: "平衡", source: "balanceText" },
        runState: { type: "value", label: "运行", source: "runText" },
        photo: { type: "value", label: "光电", source: "photoText" },
        angle: { type: "curve", channel: "angle" },
        speed: { type: "curve", channel: "speed" },
        steering: { type: "curve", channel: "steering" },
      },
    },
    {
      label: "循迹与赛道",
      columns: 3, modules: {
        /* 左边一张完整的控制卡，右边一张大图：两块顶对齐，不再拼一堆小卡片。 */
        controls: {
          type: "stack", card: true, fill: true, label: "循迹控制", span: 1, modules: {
            /* 一个按钮来回切，按钮文字始终显示"当前"方向 —— 不会看反。 */
            direction: {
              label: "方向：逆时针", bind: "direction",
              labelOf: (v) => "方向：" + ((v ?? 0) === 1 ? "顺时针" : "逆时针"),
              title: "切换行驶方向；切换后需要重新点一次赛道图设定起点",
              run: (_api) => {
                clockwise = !clockwise;
                return clockwise ? 1 : 0;
              },
            },
            directionNote: {
              type: "note",
              text: "点击右侧地图中心线摆位；方向只影响下一次点击。",
            },
            stats: {
              type: "table", label: "行驶读数", rows: [
                { label: "车速", source: "speedText" },
                { label: "行驶距离", source: "odoText" },
                { label: "所在路段", source: "segmentText" },
              ],
            },
            lineBase: {
              type: "slider", label: "循迹基础速度", wide: false, initial: 8,
              min: 0, max: 60, step: 0.5, unit: "计数/10ms",
              title: "SET L_BASE，单位是编码器计数/10ms；约 34 计数/10ms ≈ 1 m/s",
              run: setLineBase,
            },
            linePos: { type: "bar", label: "光电偏差", source: "linePos", min: -100, max: 100 },
            speedNote: {
              type: "note",
              text: "基础速度：34 计数/10ms ≈ 1 m/s（3.41 计数/mm）。",
            },
          },
        },
        map: {
          type: "xy", label: "赛道图", equalScale: true, span: 2, wide: false,
          style: { height: 580 },
          hint: "浅灰为平滑中心线，箭头为行驶方向；点击中心线摆位。",
          x: { label: "X（m）", min: -0.2, max: 3.2 },
          y: { label: "Y（m）", min: -0.2, max: 2.7 },
          /* 主线可点选（run: setPose）；圆角弧段再叠一条浅灰、不可点的线，
           * 让人一眼看出哪些地方是把尖角改圆的。 */
          lines: [
            /* 黑色 = 原始点选折线，只作背景参考：不可点选、不响应鼠标 */
            ...loops.map((loop) => ({
              ...loop, label: loop.label + "（原始）",
              static: true, background: true,
            })),
            /* 浅灰 = 平滑后的中心线（固件实际跟踪的那条）。
             * 同样可以点选（按平滑线算出的朝向更接近固件实际行为），
             * 并沿线画方向箭头，方向跟着"顺时针/逆时针"实时翻转。 */
            ...smoothedLoops.map((loop) => ({
              id: loop.id + "-smooth",
              label: loop.label + "（平滑）",
              points: loop.points,
              muted: true,
              arrows: true,
              arrowDir: () => (clockwise ? -1 : 1),
              /* 热区加宽到 34px：黑线和灰线基本重合，鼠标靠近黑线也能命中灰线 */
              hitWidth: 34,
              run: setPose,
            })),
          ],
          points: [
            { id: "J1", label: "J1", x: 1.414, y: 2.134, radius: 5 },
            { id: "J2", label: "J2", x: 2.566, y: 1.510, radius: 5 },
            { id: "car", label: "车", x: "mapX", y: "mapY", radius: 6 },
          ],
        },
      },
    },
    {
      label: "设备状态", columns: 2, modules: {
        leftMotor: { type: "bar", label: "左电机输出", source: "leftMotor", min: -100, max: 100, unit: "%" },
        rightMotor: { type: "bar", label: "右电机输出", source: "rightMotor", min: -100, max: 100, unit: "%" },
        status: { type: "status", label: "设备状态" },
        console: { type: "console", label: "原始报文" },
      },
    },
  ],
};
