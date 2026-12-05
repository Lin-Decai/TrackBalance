/* BalanceCar 自平衡循迹小车的设备适配器。
 *
 * 协议见 App/communication/comm.c：ASCII 文本行，一条命令一行回执。
 *   回读：STATUS / MAP / PID / PARAM / LINE P
 *   写入：SET <键> <值>，成功回 OK SET
 *   操作：ENABLE / DISABLE / START / STOP / ESTOP / MODE n / MPOS x y h
 *
 * 参数键（A_/S_/T_/M_/R_/L_）就是固件 SET 认的名字，parameters 面板
 * 和命令行 SET 用同一套键，写完统一回读设备值。 */
import { tracks, sharpBig, sharpSmall, cornersBig, cornersSmall } from "./track.mjs";
import { mode3Parameters } from "./mode3-parameters.mjs";

/* ---- 协议 ---------------------------------------------------------------- */

/* STATUS / MAP / PARAM / LP 回执都是平铺的 KEY=VALUE。 */
const fields = (line) => Object.fromEntries(
  [...line.matchAll(/(?:^| )([A-Z][A-Z0-9_]*)=(\S+)/g)].map(([, key, value]) => [key, value]));
const number = (text) => /^[-+]?(?:\d+\.?\d*|\.\d+)(?:e[-+]?\d+)?$/i.test(text) ? Number(text) : NaN;
const uint = (text) => /^\d+$/.test(text) && Number(text) <= 0xffffffff ? Number(text) : NaN;

const askLine = (api, command, prefix, timeout) => api.ask(command, (line) => {
  if (typeof line !== "string") return undefined;
  if (line.startsWith("ERR ")) throw new Error(line);
  if (line.startsWith(prefix)) return line;
}, timeout);

function expect(api, command, expected, prefix = false) {
  return api.ask(command, (frame) => {
    if (typeof frame !== "string") return undefined;
    if (frame.startsWith("ERR ")) throw new Error(frame);
    if (prefix ? frame.startsWith(expected) : frame === expected) return frame;
  });
}

/* ---- 采样 ---------------------------------------------------------------- */

/* PID 回执：T 回执时刻，V 各环是否已计算的位图，
 * A / S / D 依次是角度环、速度环、转向环的目标与实测，AT / ST 是对应控制时刻。 */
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

async function sample(api) {
  return parsePid(await askLine(api, "PID", "PID ", 500));
}

/* ---- 状态 ---------------------------------------------------------------- */

const MODE_REPLY = { 0: "OK MODE 0 sensor", 1: "OK MODE 1 map open", 2: "OK MODE 2 map+photo", 3: "OK MODE 3 segmented" };
const MODE_LABEL = { 0: "光电循迹", 1: "地图开环", 2: "地图 + 光电", 3: "分段循迹" };
const RUN_TEXT = { 0: "已停车", 1: "起步中", 2: "行驶中", 3: "停车中" };
/* 环岛里是故意不看光电的，STA=1（丢线）属正常，显示"丢线"会让人以为没进环。 */
const RING_TEXT = { 1: "（环岛中）" };
const ELEMENT_TEXT = ["", "90°候选", "环岛候选", "十字", "丢线转向搜索",
  "停车等待", "倒车", "转向重入", "超限保持平衡", "直道纠偏", "120°直线倒车"];
const WHY_LABEL = { 0: "—", 1: "手动停止", 2: "倾角超限", 3: "IMU 失联", 4: "电机堵转" };

const runTextOf = (status) => {
  const ring = RING_TEXT[Number(status.RG)];
  if (ring) return ring;
  return (RUN_TEXT[Number(status.RUN)] ?? String(status.RUN)) + (status.STA === "1" ? "（丢线）" : "");
};

/* PARAM 分 5 行、LINE P 分 3~4 行发，收齐已知键就提前返回；
 * 少一行也不让状态查询失败，用已经收到的部分。 */
const PARAM_KEYS = [
  "A_KP", "A_KI", "A_KD", "A_IMAX", "A_OFFSET", "A_SOFT", "FALL",
  "S_KP", "S_KI", "S_KD", "S_IMAX", "S_MAX",
  "TURN", "T_KI", "T_KD", "T_IMAX", "T_MAX", "T_GYR",
  "PZERO", "PSIGN", "PAXIS", "GB", "YB",
  "M_CPM", "M_TRACK", "M_LD", "M_KFF", "M_KYAW", "M_KPOS", "M_KPD", "M_SPEED", "M_OSCALE",
  "M_ALAT", "M_SPEEDMIN", "M_KHD", "M_DIF", "M_CSPD",
  "R_SPEED", "R_RADIUS", "R_COOL", "R_TMO", "R_STRAIGHT", "SRC", "VER",
];
const LINE_KEYS = [
  "L_KP", "L_KD", "L_KDYAW", "L_POSA", "L_DA", "L_DEAD",
  "L_STEERMAX", "L_RAMP", "L_BASE", "L_STRAIGHT",
  "L_LOSTMS", "L_SEARCH", "L_SEARCHMS",
  "L_FLIPSHARP", "L_FLIPGENTLE", "L_SHARPCANCEL", "L_STARTMS", "L_STOPMS",
  "L_ETABLE", "L_EWIN", "L_ECNT", "L_EFAST", "L_E90LOCK", "L_EHOLD", "L_ESLOW", "L_EANGLE", "L_ESRCH", "L_ECROSS", "L_EBRAKE", "L_EBFWD", "L_EBTURN", "L_ESTOP", "L_EBACK", "L_EBSLOW", "L_EBCREEP", "L_EBMS", "L_EBCNT", "L_EBMAR", "L_EHKP", "L_EHMAX", "L_ETURN", "L_EINNER", "L_EPWM", "L_EPKP", "L_EPDEAD", "L_EPEXTRA", "L_ET90", "L_E90MIN", "L_ET120", "L_ETMS", "L_ERDEG", "L_ERENTRY", "L_ERSPEED", "L_EREASE",
  "L_12BRK", "L_12STOP", "L_12BACK", "L_12CREEP", "L_12SLOW", "L_12BMS", "L_12BCNT",
  "L_12HKP", "L_12HMAX", "L_12BT", "L_12TURN", "L_12INNER", "L_12PWM", "L_12PKP",
  "L_12PDEAD", "L_12EXTRA", "L_12TMS", "L_12MAX", "L_12RAMP", "L_12EASE", "L_12HOLD",
  "L_EOMS", "L_EOCNT", "L_EXWIN", "L_EXCNT", "L_EXHOLD", "L_EXSLOW", "L_EXSPD",
  "L_ESPD", "L_ESDIFF", "L_ELSPD", "L_ERWIN", "L_ERCNT", "L_ERHOLD", "L_ERSLOW",
  "L_EREXIT", "L_ERMAX", "L_ERRAMP", "L_EOHOLD", "L_EXEASE", "L_EXRAMP", "L_EREASE_R",
  "L_E90MAX", "L_E90RAMP",
];
const LINE_KEYS_V17 = [...LINE_KEYS, "L_ESPWM"];
const LINE_KEYS_V18 = [...LINE_KEYS_V17, "L_12BANGLE", "L_12BINNER", "L_12BPWM"];
const LINE_KEYS_V19 = [
  ...LINE_KEYS_V18,
  "L_12SSPD", "L_12SCNT", "L_12SMS", "L_12TMIN", "L_12FSPD", "L_12FDIFF",
];

async function collect(api, command, prefix, keys, timeout = 900) {
  const values = {};
  try {
    await api.ask(command, (frame) => {
      if (typeof frame !== "string" || !frame.startsWith(prefix)) return undefined;
      /* 必须转成数值：控制台按 typeof 比对回读值，字符串会被当成"未回读"。 */
      for (const [key, text] of Object.entries(fields(frame))) {
        const parsed = number(text);
        values[key] = Number.isFinite(parsed) ? parsed : text;
      }
      return keys.every((key) => key in values) ? true : undefined;
    }, timeout);
  } catch (error) {
    if (api.signal.aborted) throw error;
  }
  return values;
}

function mode3SegmentText(mode3, reverse) {
  if (!mode3.PH || mode3.PH === "0") return "—";
  const index = Number(mode3.SEG);
  const node = (n) => "M" + String(n).padStart(2, "0");
  const from = index === 0 ? "M02→M01 四分之一点" : node(index + 1);
  const to = index === opticalPath.length - 2 ? "M27/M28 中点" : node(index + 2);
  return reverse ? to + " → " + from : from + " → " + to;
}

async function readStatus(api) {
  const status = fields(await askLine(api, "STATUS", "STATUS "));
  const map = fields(await askLine(api, "MAP", "MAP "));
  const params = await collect(api, "PARAM", "PARAM ", PARAM_KEYS);
  const version = Number(params.VER);
  const lineKeys = version >= 19 ? LINE_KEYS_V19 : version >= 18 ? LINE_KEYS_V18 : version >= 17 ? LINE_KEYS_V17 : LINE_KEYS;
  const tuning = await collect(api, "LINE P", "LP ", lineKeys);

  const enabled = status.EN === "1";
  const run = Number(status.RUN);
  const mode = Number(map.MODE);
  const mode3 = mode === 3
    ? fields(await askLine(api, "MODE3", "MODE3 "))
    : {};
  const mode3Tuning = mode === 3
    ? await collect(api, "MODE3 P", "M3 ", mode3Parameters.filter(({ key }) => {
        if (key === "O3_HKP") return version >= 33;
        if (key === "O3_OFFSPD") return version >= 35;
        if (key === "H3_CTHOLD") return version >= 36;
        if (key === "H3_CTPWM") return version >= 37;
        if (key === "H3_PREMM" || key === "H3_PRESPD") return version >= 38;
        if (key === "O3_LBACK" || key === "O3_LBMS") return version >= 34;
        if (key === "O390_BACK" || key === "O390_BMS") return version >= 29;
        if (key === "O390_ANG" || key === "O312_ANG") return version >= 28;
        if (["O3_UP", "O3_I", "O3_OVR"].includes(key)) return version >= 24;
        return true;
      })
        .map(({ key }) => key))
    : {};
  const average = (Number(status.SL) + Number(status.SR)) / 2;
  const odo = Number(map.ODO);
  /* 里程当量直接取设备回读值，跟着 M_CPM 走，别在这里再写一份常数。 */
  const cpm = Number.isFinite(params.M_CPM) && params.M_CPM > 0.1 ? params.M_CPM : 3.41;

  return {
    running: enabled || run !== 0,
    values: {
      ...params,
      ...tuning,
      ...mode3Tuning,
      mode3Phase: ["历史混合", "蠕动巡线", "候选观察", "丢线找线", version >= 34 ? "丢线短退" : "弯前减速", "近原地转向",
        version >= 32 ? "停转与回角" : "出弯低速", "恢复找线", "等重新摆位", "低速回退找角点"][Number(mode3.PH)],
      mode3Segment: mode3SegmentText(mode3, map.SRV === "1"),
      mode3Turn: mode3.C && mode3.C !== "0"
        ? mode3.C + "° · " + (Number(mode3.DIR) < 0 ? "左" : "右") + " · " + mode3.ANG + "°"
        : "—",
      mode3Edge: Number(mode3.SEG) === (map.SRV === "1" ? 0 : opticalPath.length - 2) && mode3.PH !== "0"
        ? mode3.REM + " mm · " + mode3.STABLE + " ms" : "—",
      mode3Pose: mode3.PH && mode3.PH !== "0" ? mode3.LAT + " mm · " + mode3.HDERR + "°" : "—",
      mode3Brake: (["4", "5", "9"].includes(mode3.PH) || mode3.WHY === "3") && mode3.WS !== undefined
        ? (mode3.WK === undefined ? mode3.WS : mode3.WK) + " 计数/10ms · " +
          (mode3.PG === undefined ? "" : mode3.PG + " °/s") +
          (mode3.STILL === undefined ? "" : " · " + mode3.STILL + " ms") : "—",
      mode3Reason: ({ 1: "转角或时间到限，继续找线", 2: "交接点证据不足", 3: "弯前减速超时", 4: "回退未见角点，恢复找线" })[mode3.WHY] ?? "—",
      mapX: Number(map.X) / 1000,
      mapY: Number(map.Y) / 1000,
      mapHeading: Number(map.HD),
      /* 参数来源：0 = 固件默认值，1 = Flash 记录。
       * 烧录后如果还是「Flash 记录」，说明你看到的不是新固件的默认值。 */
      paramSourceText: Number(params.SRC) === 1
        ? "Flash 记录（不是新固件的默认值）"
        : "固件默认值",
      paramVersionText: params.VER === undefined ? "—" : "v" + params.VER,
      linePos: Number(status.POS),
      /* 五路光电：位图 B 的 bit0..bit4，亮=1。界面用 5 个小灯显示 */
      s0: (Number("0x" + status.B) & 0x01) ? "●" : "·",
      s1: (Number("0x" + status.B) & 0x02) ? "●" : "·",
      s2: (Number("0x" + status.B) & 0x04) ? "●" : "·",
      s3: (Number("0x" + status.B) & 0x08) ? "●" : "·",
      s4: (Number("0x" + status.B) & 0x10) ? "●" : "·",
      /* 当前路段：和助手沟通"在哪个位置"用 */
      segText: (map.RDY === "1")
        ? "第 " + map.WP + " / " + map.N + " 段" + (map.FIN === "1" ? "（已走完）" : "")
        : "未选起点",
      /* 圈末自校准：OSC 是当前生效值，CAL 是上一圈实测的「路径长/推算里程」。
       * CAL 缺失（旧固件）时显示 —，不要显示 0 误导人。 */
      mapOscaleText: map.OSC === undefined ? "—（固件不支持）" : Number(map.OSC).toFixed(3),
      /* 混合模式：丢线不是故障。LS = 这次丢线以来推算走了多少 mm。
       * 250ms 后开始降速，超过 1000mm 固件才停车。 */
      /* 地标对齐：光电看到 Y 口/十字时，把地图位姿拉回真实坐标。
       * 挪得越多说明里程比例越不对 —— 这是调 M_OSCALE 的直接依据。 */
      /* 地标识别（2026-11-25）：十字 / Y 口 / 120°折返 / 直角 四种。
       * KIN = 本拍识别到的类型，AR = 有没有"上一段直道跑正过"这个前提。
       * 没 AR 的话看到什么都不动位姿 —— 这是防误判的闸门。 */
      mapLmKindText: map.KIN === undefined
        ? "—（旧固件）"
        : (Number(map.KIN) === 0
          ? (map.AR === "1" ? "没看到地标（已就绪）" : "没看到地标（未跑正，不认）")
          : ["", "十字", "Y 口", "120°折返", "直角"][Number(map.KIN)]
            + (map.AR === "1" ? "（已识别）" : "（未跑正，不动位姿）")),
      mapLmText: map.LM === undefined
        ? "—（固件不支持）"
        : (Number(map.LM) <= 0
          ? "没触发过"
          : "拉了 " + Math.round(Number(map.LM)) + " mm"
            + (Number(map.LM) >= 200 ? "（里程偏差明显，可据此调 M_OSCALE）" : "")),
      /* 直道/弯道分区（2026-11-25）：所有弯道纯预建图开环，只有直道让光电闭环。
       * ZN 是固件查表的结果，POS 是光电此刻测到的横向偏差，
       * HDI 是航向积分 s_head —— 弯道里 POS 应该一直是 0（光电被关掉了）。 */
      mapZoneText: map.ZN === undefined
        ? "—（旧固件，只有拉直段开环）"
        : (map.ZN === "1"
          ? "弯道：纯预建图开环（光电已关）"
          : "直道：光电闭环"),
      mapCorrectText: map.POS === undefined
        ? "—（固件不支持）"
        : (map.ZN === "1"
          ? "光电已关（POS 不参与）"
          : "偏差 " + Math.round(Number(map.POS))
            + "，修正 " + Number(map.STP || 0).toFixed(1)
            + "，航向积分 " + Math.round(Number(map.HDI || 0)) + "°"),
      mapLostText: map.LS === undefined
        ? "—（固件不支持）"
        : (Number(map.LS) <= 0
          ? "看得到线"
          : "丢线 " + Math.round(Number(map.LS)) + " mm"
            + (Number(map.LS) >= 1000 ? "（超 1m，已停车）" : "（按地图继续找）")),
      /* 丢线找线（2026-11-25 第6版）：
       *   FS=1            伪丢线：带子卡在两个探头之间，光电环继续跑、
       *                   POS 是按最近帧趋势外推出来的（PRA 是趋势斜率）
       *   SD≠0            真丢线：搜索接管，往 SD 方向打 ±8（被限幅卡到 ~6）
       *   BL>0 但 FS=0/SD=0  丢线但不在纠偏区（按用户划的范围保持开环） */
      mapFindText: (map.BL === undefined || map.CPF === undefined)
        ? "—（固件不支持）"
        : (Number(map.BL) <= 0
          ? (Number(map.CPF) === 0
            ? "看得到线，不需要修正"
            : "看得到线，按偏差修正 " + Number(map.CPF).toFixed(1))
          : (map.FS === "1"
            ? "伪丢线 " + Math.round(Number(map.BL)) + "ms（带子在两探头之间）"
              + " → 光电继续，POS 外推 " + Math.round(Number(map.POS))
              + "（趋势 " + Number(map.PRA || 0).toFixed(0) + "/拍）"
            : (map.SD !== undefined && Number(map.SD) !== 0
              ? "真丢线 " + Math.round(Number(map.BL)) + "ms → 搜索往"
                + (Number(map.SD) > 0 ? "右" : "左") + "，已 "
                + (Number(map.SW || 0) / 1000).toFixed(1) + "s（8s 后交回地图）"
              : "丢线 " + Math.round(Number(map.BL)) + "ms（此段不纠偏，保持开环）"))),
      /* 分区位掩码：bit0 拉直开环 / bit1 弯道 / bit2 光电辅助区。
       * 用来回答"这一段到底为什么是开环/闭环"。 */
      mapZoneBitsText: map.ZB === undefined
        ? "—（固件不支持）"
        : ((Number(map.ZB) & 1 ? "拉直开环 " : "")
          + (Number(map.ZB) & 2 ? "弯道 " : "")
          + (Number(map.ZB) & 4 ? "光电辅助区 " : "")
          + (Number(map.ZB) === 0 ? "直道（光电闭环）" : "")).trim(),
      mapCalibText: (map.CAL === undefined || Number(map.CAL) <= 0)
        ? "还没跑完过一圈"
        : Number(map.CAL).toFixed(3) + (Math.abs(Number(map.CAL) - 1) < 0.01
          ? "（里程已准）"
          : "（这一圈偏 " + Math.round((Number(map.CAL) - 1) * 100) + "%，已自动修正）"),
      balanceOn: enabled,
      runOn: run !== 0,
      runState: run,
      track: smallSelected,
      balanceText: enabled ? "已开启" : "已关闭",
      leftMotor: Number(status.PL),
      rightMotor: Number(status.PR),
      runText: runTextOf(status),
      /* mapMode 必须是【设备实际值】，不能只是 setMode 时自己 publish 的期望值。
       * 原来只写了 modeText，mapMode 永远停留在"控制台以为的"，于是：
       *   · MODE 1 因 ERR busy 被拒时，界面照样显示地图模式，固件还是 MODE 0
       *     —— 发车起的是光电循迹，人以为地图在控制；
       *   · 固件被重新烧录/复位后，控制台还以为模式没变，再也不会补发 MODE。
       * 2026-11-24 实车白跑两轮就是它。 */
      mapMode: Number.isFinite(mode) ? mode : 0,
      modeText: MODE_LABEL[mode] ?? String(map.MODE),
      poseText: "(" + map.X + ", " + map.Y + ") mm · " + map.HD + "°",
      speedText: Number.isFinite(average)
        ? Math.round(average * 100 / cpm) + " mm/s" : "—",
      odoText: Number.isFinite(odo) ? (odo / 1000).toFixed(2) + " m" : "—",
      pitchText: status.P + "°",
      yawRateText: status.GZ + " °/s",
      photoMask: Number.parseInt(status.B, 16) || 0,
      photoBitsText: "0x" + status.B,
      lineStateText: RING_TEXT[Number(status.RG)] ??
        (ELEMENT_TEXT[Number(status.EL)] || (status.STA === "1" ? "丢线" : "正常")),
      steerText: status.STEER + " 计数/10ms",
      errText: status.ER,
      pTermText: status.PP,
      dTermText: status.PD,
      yTermText: status.PY,
      hTermText: status.PH,
      whyText: WHY_LABEL[status.WHY] ?? String(status.WHY),
      mapReady: map.RDY === "1",
      /* 角点：只让当前图源的有效，另一张图给 null -> 组件隐藏。
       * 必须放在 status.values 里，因为「当前赛道」是 local 控件（拿不到 api）。 */
      ...Object.fromEntries([
        ...(Array.isArray(cornersBig) ? cornersBig : []).flatMap((c, i) => [
          ["cbx" + i, smallSelected ? null : c.x],
          ["cby" + i, smallSelected ? null : c.y],
        ]),
        ...(Array.isArray(cornersSmall) ? cornersSmall : []).flatMap((c, i) => [
          ["csx" + i, smallSelected ? c.x : null],
          ["csy" + i, smallSelected ? c.y : null],
        ]),
      ]),
      mapPathText: map.RDY === "1"
        ? map.N + " 点" + (map.FIN === "1" ? " · 已走完" : "") : "无路径",
      lookText: "第 " + map.WP + " 段 · " +
        (Number.isFinite(Math.sqrt(Number(map.DS))) ? Math.round(Math.sqrt(Number(map.DS))) : "—") +
        " mm",
      mapCheckText: map.BLK === "1" ? "⚠ 方向不符" : "正常",
      mapSteerText: map.ST + " 计数/10ms",
      mapSpeedText: map.SP + " 计数/10ms",
      mapCurveText: map.K,
    },
    rows: [
      ["平衡", enabled ? "已开启" : "已停止"],
      ["运行", runTextOf(status)],
      ["运行模式", MODE_LABEL[mode] ?? String(map.MODE)],
      ["倾角", status.P + "°"],
      ["轮速", status.SL + " / " + status.SR + " 计数/10ms"],
      ["光电", "0x" + status.B + " · 偏差 " + status.POS],
      ["地图", map.RDY === "1"
        ? "路径 " + map.N + " 点 · 前视 " + map.WP + (map.FIN === "1" ? " · 已走完" : "")
        : "无路径"],
      ["推算位姿", "(" + map.X + ", " + map.Y + ") mm · " + map.HD + "°"],
      ["里程", map.ODO + " mm"],
      /* 地图控制器真正在用的量：该拐不拐时看这一行就知道是算不出来还是没执行。 */
      ["地图输出", "转向 " + map.ST + " · 速度 " + map.SP + " · 曲率 " + map.K],
      ["方向", map.BLK === "1" ? "与环线方向不一致，请重新摆位" : "正常"],
      ["电机", status.PL + " / " + status.PR + " %"],
      ["停机原因", WHY_LABEL[status.WHY] ?? String(status.WHY)],
    ],
  };
}

/* ---- 配置写入 ------------------------------------------------------------ */

/* 控制台唯一的写入口：逐条 SET，等 OK SET。写完由控制台自动回读 status。 */
async function write(api, changes) {
  for (const [key, value] of Object.entries(changes)) {
    await expect(api, "SET " + key + " " + String(value), "OK SET");
  }
}

/* ---- 操作 ---------------------------------------------------------------- */

const MESSAGE = { enabled: "平衡已开启。", disabled: "平衡已关闭，电机已停。" };

async function setBalance(api, on) {
  await expect(api, on ? "ENABLE" : "DISABLE", on ? "OK ENABLE" : "OK DISABLE");
  /* DISABLE 会同时停循迹和电机；发车/停车开关必须一起归位，
   * 不能还停在“停车”状态等用户再点一次。 */
  api.publish(on ? { balanceOn: true } : { balanceOn: false, runOn: false });
  return on ? MESSAGE.enabled : MESSAGE.disabled;
}

async function startRun(api) {
  /* 先卡住"页面和固件模式不一致"：发车指令是同一句 START，
   * 固件按自己的 MODE 决定起哪一路 —— 界面在地图页、固件却是 MODE 0 时，
   * 起来的是光电循迹，日志里只会看到地图的旁路推算在乱走。
   * 这种情况必须拒绝，不能让车带着错误的预期上路。 */
  const mode = Number(api.values.mapMode ?? 0);
  const want = api.desiredMode;
  if (Number.isFinite(want) && want !== mode) {
    throw new Error("固件当前是「" + (MODE_LABEL[mode] ?? mode) + "」，不是本页对应的「" +
      (MODE_LABEL[want] ?? want) + "」。先等它切过去（车在停车减速时切不了），再发车。");
  }
  /* 地图/混合模式必须先在地图上点过起点，否则地图会按错的位姿开车。 */
  if (mode !== 0 && Number(api.values.mapReady ?? 0) !== 1) {
    throw new Error("还没选起点：请先在赛道图上点一下（发 MPOS），MAP 里 RDY=1 再发车。");
  }
  /* 上一圈已经走完（FIN=1）时固件会拒绝发车 —— 它怕你挪过车，还按旧位姿开。
   * 但跑完一圈车本来就停在起点段上，位姿是对的，这里用当前位姿重新下发一次
   * MPOS 解掉这个锁，省掉"报错→自己去点地图→再发车"那一步。
   * ⚠ 如果你是【把车拿起来放到别处】的，请先在赛道图上点一下再发车，
   *   否则会按上一圈的旧位姿起步。 */
  let rearmed = false;
  if (mode !== 0 && Number(api.values.mapFinished ?? 0) === 1) {
    const xmm = Math.round(Number(api.values.mapX) * 1000);
    const ymm = Math.round(Number(api.values.mapY) * 1000);
    const h10 = Math.round(Number(api.values.mapHeading) * 10);
    if (Number.isFinite(xmm) && Number.isFinite(ymm) && Number.isFinite(h10)) {
      await expect(api, "MPOS " + xmm + " " + ymm + " " + h10, "OK MPOS");
      rearmed = true;
    }
  }
  await expect(api, "START", "OK START");
  api.publish({ balanceOn: true, runOn: true });
  return {
    message: rearmed
      ? "已发车（上一圈已走完，已按当前位置重新摆位）。"
      : "已发车。",
    started: true,
  };
}

/* 停车是安全动作：只等下位机收下命令，不等回执 —— 链路一忙，按钮卡在
 * "待确认"而车还在跑，这是不能接受的。 */
async function stopRun(api) {
  await api.send("STOP");
  return "已发送停车，平衡保持（请确认车已停住）。";
}

async function emergencyStop(api) {
  await expect(api, "ESTOP", "OK ESTOP ", true);
  /* 急停后平衡和循迹都退出了，发车开关必须一起复位，
   * 否则按钮还显示"停车"，下次得先点一次多余的停车才能发车。 */
  api.publish({ balanceOn: false, runOn: false });
  return "已紧急停机，电机断电。";
}

async function setMode(api, mode) {
  await expect(api, "MODE " + mode, MODE_REPLY[mode]);
  api.publish({ mapMode: mode, modeText: MODE_LABEL[mode] });
  return "已切到" + MODE_LABEL[mode] + "。";
}

async function calibrateGyro(api) {
  await expect(api, "CALGYRO", "OK CALGYRO ", true);
  return "陀螺校准中，保持静止约 1 秒。";
}

/* 把固件里编译进去的默认参数写回设备并落盘。
 * 解决的是"烧了新固件，参数却还是 Flash 里上一版的"——上电时
 * Settings_Init() 会拿 Flash 记录覆盖 param.c 的默认值。
 * 以前靠改 SETTINGS_VERSION 硬作废，但那会一起清掉现场调好的其它参数。 */
async function loadFirmwareDefaults(api) {
  await expect(api, "DEFAULTS", "OK DEFAULTS:", true);
  return "已载入固件默认参数并写入 Flash。";
}

async function calibrateZero(api) {
  await expect(api, "ZERO", "OK ZERO");
  return "零点已标定。";
}

/* ---- 赛道 ---------------------------------------------------------------- */

/* 有向面积 > 0 是逆时针；统一成逆时针后「顺时针」只改朝向的正负。 */
const area = (points) => points.reduce((sum, [x, y], index) => {
  const [nextX, nextY] = points[(index + 1) % points.length];
  return sum + (x * nextY - nextX * y);
}, 0) / 2;
const shapes = Object.fromEntries(tracks.map(({ id, points }) =>
  [id, area(points) > 0 ? points : [...points].reverse()]));

/* 坐标范围写死，不用自动缩放：自动缩放会把车的位置也算进去，
 * 车一动整张图就跟着抖。车在范围外时那个圆点自己会隐藏。 */
const trackViews = {
  big: { points: shapes.big, x: [-0.2, 3.2], y: [-0.2, 2.7] },
  small: { points: shapes.small, x: [0.1, 1.3], y: [0.1, 1.7] },
};

/* 两张赛道共用一个 xy 视图：切换只改折线和坐标范围，视图下次重画时生效。
 * 坐标只在这里写一份，默认画大赛道。 */
/* 角点：固定 52 个槽位（48 大赛道 + 4 小赛道）。
 * xy 组件的点在构造时固定下来，之后只能就地改【对象本身】的 x/y/label；
 * 不属于当前图源的那一套推到视野外（组件判定 outside 就隐藏），
 * 这样切换赛道时不会串台。 */
const cornerSlots = [
  ...(Array.isArray(cornersBig) ? cornersBig : []).map((c, i) =>
    ({ id: "cb" + i, label: c.name, x: -99, y: -99, radius: 2.5, static: true, bx: c.x, by: c.y })),
  ...(Array.isArray(cornersSmall) ? cornersSmall : []).map((c, i) =>
    ({ id: "cs" + i, label: c.name, x: -99, y: -99, radius: 2.5, static: true, bx: c.x, by: c.y })),
];
function applyCorners(small) {
  const bigCount = Array.isArray(cornersBig) ? cornersBig.length : 0;
  cornerSlots.forEach((slot, index) => {
    const active = small ? index >= bigCount : index < bigCount;
    slot.label = active ? (small ? cornersSmall[index - bigCount] : cornersBig[index]).name : "";
    slot.x = active ? slot.bx : -99;
    slot.y = active ? slot.by : -99;
  });
}
applyCorners(false);
const map = {
  type: "xy", label: "赛道图", equalScale: true,
  style: { height: 520 },
  x: { label: "X（m）" },
  y: { label: "Y（m）" },
  /* 点图独立于点方向：方向只改朝向；行驶中禁止改位姿。 */
  lines: [
    /* 原始折线：纯黑、只作背景，鼠标靠近不放大、也不能点选 */
    /* 原始折线（未平滑）三条：主环 + 左右环岛。纯黑、只作背景。
     * 小赛道只有一条，其余槽位在 switchTrack 里置空。 */
    ...((Array.isArray(sharpBig) ? sharpBig : []).map((pts, index) => ({
      label: "原图" + (index + 1), points: pts, color: "var(--ink)", strokeWidth: 1.2, static: true,
    }))),
    { label: "中心线", enabledWhen: (v) => !v.runOn, run: setPose },
  ],
  points: [
    /* 每个原始角点的名字（与 track.json 节点名一致）：用于沟通「在哪一段」 */
    /* 角点：固定槽位，切换赛道时就地改坐标（离线也有效） */
    ...cornerSlots,
    /* 车的圆点 + 朝向箭头：heading 是地图航向（度，逆时针为正），
     * 直接取 MAP 回执的 HD，这样一眼就能看出"车头朝哪、和路径差多少"。 */
    { id: "car", label: "车", x: "mapX", y: "mapY", radius: 6, heading: "mapHeading", color: "var(--ink)" },
  ],
};

/* 「小赛道」开关本身只换这张图。固件用哪张路径表，由 setPose 在发 MPOS 之前先发 TRACK 0|1。
 * 2026-11-23 之前没有这一步，固件一直用大赛道，在小图上摆车等于把车放到大赛道的错位置。 */
let smallSelected = false;
async function switchTrack(api, small) {
  smallSelected = Boolean(small);
  const view = trackViews[small ? "small" : "big"];
  /* 不能写死 lines[0] —— 0 号是背景原图，中心线是另一条 */
  const center = map.lines.find((line) => line.label === "中心线");
  if (center) center.points = view.points;
  /* 角点：就地切换当前图源那一套，另一套推到视野外隐藏 */
  applyCorners(small);
  /* 背景原图：小赛道只有一条，其余槽位置空；大赛道三条（主环+两个环岛） */
  const bg = Array.isArray(small ? sharpSmall : sharpBig) ? (small ? sharpSmall : sharpBig) : [];
  let slot = 0;
  for (const line of map.lines) {
    if (!line.static) continue;
    line.points = bg[slot] ?? [];
    slot += 1;
  }
  map.x.min = view.x[0];
  map.x.max = view.x[1];
  map.y.min = view.y[0];
  map.y.max = view.y[1];
  /* 点「小赛道/主赛道」就发 TRACK，不能等到点赛道图才切固件路径表。 */
  if (api) {
    await expect(api, "TRACK " + (smallSelected ? 1 : 0),
      smallSelected ? "OK TRACK 1 small" : "OK TRACK 0 official");
    return { value: smallSelected, message: "已切换到" + (smallSelected ? "小赛道" : "主赛道") + "。" };
  }
  return smallSelected;
}
/* 模块加载时只把视图初始化成大赛道，不连接也就没有 TRACK 可发。 */
switchTrack(null, false);

/* 两个开关都只在本地生效（local），不发给设备，没连设备也能点。 */
let clockwise = false;
function selectDirection(_api, value) {
  clockwise = value;
  return value;
}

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

/* 点一下中心线就把车摆到那里：位置是点中的点，朝向取所在线段的方向。
 * MPOS x y h：h 单位 0.1°、位置 mm。固件按车头朝向自动判断环绕方向，
 * 所以「顺时针」开关只是把朝向转到切线的另一侧。 */
async function setPose(api, { x, y, points }) {
  const index = segmentAt(points, x, y);
  const [ax, ay] = points[index];
  const [bx, by] = points[index + 1];
  const segmented = api.desiredMode === 3;
  const sign = clockwise ? -1 : 1;
  const deg = (Math.atan2((by - ay) * sign, (bx - ax) * sign) * 180 / Math.PI + 360) % 360;
  const xmm = Math.round(x * 1000);
  const ymm = Math.round(y * 1000);
  const small = !segmented && smallSelected;
  await expect(api, "TRACK " + (small ? 1 : 0),
    small ? "OK TRACK 1 small" : "OK TRACK 0 official");
  await expect(api, "MPOS " + xmm + " " + ymm + " " + (Math.round(deg * 10) % 3600), "OK MPOS");
  api.publish({ mapX: x, mapY: y });
  return "起点 (" + xmm + ", " + ymm + ") mm · " + deg.toFixed(1) + "° · " +
    (sign < 0 ? "顺时针" : "逆时针");
}

const corner = (name) => {
  const { x, y } = cornersBig.find((point) => point.name === name);
  return [x, y];
};
const midpoint = (a, b) => corner(a).map((coord, i) => (coord + corner(b)[i]) / 2);
const opticalEntry = corner("M02").map((coord, i) => coord + (corner("M01")[i] - coord) / 4);
const hybridEntry = midpoint("M27", "M28");
const opticalPath = [opticalEntry,
  ...Array.from({ length: 26 }, (_, i) => corner("M" + String(i + 2).padStart(2, "0"))),
  hybridEntry];
const officialPath = tracks.find(({ id }) => id === "big").points;
const segmentedMap = {
  ...map,
  x: { ...map.x },
  y: { ...map.y },
  lines: [
    ...sharpBig.map((points) => ({ label: "实物赛道", static: true, points, color: "var(--ink)", strokeWidth: 1 })),
    { label: "历史混合", points: [hybridEntry, ...officialPath.slice(188),
      ...officialPath.slice(1, segmentAt(officialPath, ...opticalEntry) + 1), opticalEntry], enabledWhen: (v) => !v.runOn, run: setPose },
    { label: "蠕动光电", points: opticalPath, enabledWhen: (v) => !v.runOn, run: setPose, color: "#b95b32" },
  ],
  points: [
    ...cornersBig.map(({ name: label, x, y }) => ({ label, x, y })),
    map.points[map.points.length - 1],
  ],
};

/* ---- 参数面板 ------------------------------------------------------------ */

const parameter = (key, label, min, max, step, unit) => ({ key, label, min, max, step, unit });
const balanceParameters = [
  parameter("A_KP", "直立 Kp", 0, 20, 0.1),
  parameter("A_KI", "直立 Ki", 0, 5, 0.01),
  parameter("A_KD", "直立 Kd", 0, 50, 0.5),
  parameter("A_IMAX", "直立积分限幅", 0, 1000, 10),
  parameter("A_OFFSET", "静摩擦补偿", 0, 100, 1, "%"),
  parameter("A_SOFT", "补偿渐入区", 0, 100, 1, "%"),
  parameter("FALL", "倒地保护角", 10, 180, 1, "°"),
];
const speedParameters = [
  parameter("S_KP", "速度 Kp", 0, 10, 0.05),
  parameter("S_KI", "速度 Ki", 0, 2, 0.005),
  parameter("S_KD", "速度 Kd", 0, 10, 0.05),
  parameter("S_IMAX", "速度积分限幅", 0, 500, 5),
  parameter("S_MAX", "目标倾角限幅", 1, 30, 0.5, "°"),
  parameter("TURN", "转向 Kp", 0, 20, 0.1),
  parameter("T_KI", "转向 Ki", 0, 5, 0.05),
  parameter("T_KD", "转向 Kd", 0, 5, 0.05),
  parameter("T_IMAX", "转向积分限幅", 0, 200, 1),
  parameter("T_MAX", "差速限幅", 1, 100, 1, "%"),
];
const trackingParameters = [
  parameter("L_KP", "位置 P", 0, 2, 0.005),
  parameter("L_KD", "偏差 D", 0, 5, 0.05),
  parameter("L_KDYAW", "陀螺阻尼", -0.5, 0.5, 0.005),
  parameter("L_POSA", "位置低通", 0.05, 1, 0.01),
  parameter("L_DA", "微分低通", 0.02, 1, 0.01),
  parameter("L_DEAD", "中心死区", 0, 100, 1),
  parameter("L_STEERMAX", "速差限幅", 1, 30, 0.5, "计数/10ms"),
  parameter("L_RAMP", "速差斜坡", 0, 50, 1),
  parameter("L_BASE", "基础速度", 0, 60, 0.5, "计数/10ms"),
  /* 转向环反馈用陀螺的比例。缓弯（R≈1200mm）需要 8.3°/s，
   * 而编码器差速的分辨率只有 8.6°/s —— 缓弯必须靠陀螺才控得住。 */
  parameter("T_GYR", "转向环用陀螺反馈（0=编码器）", 0, 1, 0.1),
  parameter("L_STRAIGHT", "直道速度", 0, 60, 0.5, "计数/10ms"),
  parameter("L_LOSTMS", "丢线判定", 10, 2000, 10, "ms"),
  parameter("L_SEARCH", "找回转向力", 0, 30, 0.5),
  parameter("L_SEARCHMS", "找回超时", 100, 10000, 100, "ms"),
  parameter("L_FLIPSHARP", "直角弯掉头角", 20, 300, 5, "°"),
  parameter("L_FLIPGENTLE", "缓弯掉头角", 20, 300, 5, "°"),
  parameter("L_SHARPCANCEL", "直角防误触发", 0, 2000, 10, "ms"),
  parameter("L_STARTMS", "起步斜坡", 0, 5000, 50, "ms"),
  parameter("L_STOPMS", "停车斜坡", 0, 5000, 50, "ms"),
];

const elementParameters = [
  parameter("L_ETABLE", "光电表 0 原版 / 1 增强", 0, 1, 1, ""),
  parameter("L_EWIN", "90°候选观察窗口", 10, 3000, 1, "ms"),
  parameter("L_ECNT", "90°候选窗口最大前进计数", 1, 5000, 1, "count"),
  parameter("L_EFAST", "90°立即全白窗口", 10, 1000, 1, "ms"),
  parameter("L_E90LOCK", "90°动作结束后防重复识别", 0, 5000, 1, "ms"),
  parameter("L_EHOLD", "候选、停稳及重见线确认时间", 10, 1000, 1, "ms"),
  parameter("L_ESLOW", "90°候选速度", 0, 20, 0.05, "count/10ms"),
  parameter("L_EBRAKE", "倒车前严格停稳等待", 50, 5000, 1, "ms"),
  parameter("L_EBFWD", "90°严格等待后倒车前允许的单轮前进速度", 0, 10, 1, "计数/10ms"),
  parameter("L_EBTURN", "倒车结束后等待转弯", 0, 5000, 1, "ms"),
  parameter("L_ESTOP", "停车轮速阈值", 0, 10, 0.05, "count/10ms"),
  parameter("L_EBACK", "倒车速度幅值", 0.1, 20, 0.05, "count/10ms"),
  parameter("L_EBSLOW", "距转前参考点进入低速的轮计数", 0, 5000, 1, "计数"),
  parameter("L_EBCREEP", "接近参考点后的倒车速度", 0.1, 20, 0.1, "计数/10ms"),
  parameter("L_EBMS", "倒车超时", 50, 10000, 1, "ms"),
  parameter("L_EBCNT", "倒车最大轮计数", 1, 5000, 1, "count"),
  parameter("L_EHKP", "回退航向修正增益", 0, 3, 0.05, ""),
  parameter("L_EHMAX", "回退航向修正上限", 0, 20, 0.05, "count/10ms"),
  parameter("L_ETURN", "重入外轮目标速度", 0.1, 20, 0.05, "count/10ms"),
  parameter("L_EINNER", "重入内轮前进速度", 0, 15, 0.05, "计数/10ms"),
  parameter("L_EPWM", "重入差速占空比上限", 1, 200, 1, "%"),
  parameter("L_EPKP", "转向航向比例", 0.01, 3, 0.01, ""),
  parameter("L_EPDEAD", "转向航向死区", 0, 30, 0.5, "°"),
  parameter("L_EPEXTRA", "角度到位未见线的补搜角", 0, 90, 1, "°"),
  parameter("L_ET90", "90°重入目标偏航", 0, 180, 1, "°"),
  parameter("L_E90MIN", "90°交回循迹前最小偏航", 0, 180, 1, "°"),
  parameter("L_ETMS", "重入超时", 100, 12000, 1, "ms"),
  parameter("L_E90MAX", "差速上限", 1, 30, 0.05, "计数/10ms"),
  parameter("L_E90RAMP", "每拍差速变化上限", 0, 50, 0.05, "计数/10ms"),
  parameter("L_EREASE", "每拍目标速度变化上限", 0, 20, 0.05, "count/10ms"),
];
const corner120Parameters = [
  parameter("L_ESPD", "丢线后初次搜索速度", 0, 20, 0.01, "计数/10ms"),
  parameter("L_ESDIFF", "丢线后初次搜索差速", 0, 30, 0.01, "计数/10ms"),
  parameter("L_ESPWM", "丢线后初次搜索差速 PWM 上限", 1, 100, 1, "%"),
  parameter("L_EANGLE", "初次找线转到此角度后倒车", 1, 180, 0.05, "°"),
  parameter("L_12BRK", "倒车前减速最长等待", 50, 5000, 1, "ms"),
  parameter("L_12STOP", "倒车前停稳轮速", 0, 10, 0.01, "计数/10ms"),
  parameter("L_12BANGLE", "倒车回正偏航角", 1, 180, 0.05, "°"),
  parameter("L_12BACK", "弧线倒车外轮速度幅值", 0.1, 20, 0.01, "计数/10ms"),
  parameter("L_12BINNER", "弧线倒车内轮速度幅值", 0, 15, 0.01, "计数/10ms"),
  parameter("L_12BPWM", "转向倒车差速 PWM 上限", 1, 200, 1, "%"),
  parameter("L_12CREEP", "接近倒车距离上限的外轮速度", 0.1, 20, 0.01, "计数/10ms"),
  parameter("L_12SLOW", "距倒车距离上限多少计数时减速", 0, 5000, 1, "计数"),
  parameter("L_12BMS", "弧线倒车时限", 50, 10000, 1, "ms"),
  parameter("L_12BCNT", "弧线倒车距离上限", 1, 5000, 1, "计数"),
  parameter("L_12SSPD", "直线倒车速度幅值", 0.1, 20, 0.01, "计数/10ms"),
  parameter("L_12SCNT", "直线倒车目标距离", 0, 5000, 1, "计数"),
  parameter("L_12SMS", "直线倒车时限", 50, 10000, 1, "ms"),
  parameter("L_12BT", "倒车后转向前等待", 0, 5000, 1, "ms"),
  parameter("L_12TMIN", "正式前转开始认中线的偏航角", 0, 180, 0.05, "°"),
  parameter("L_12FSPD", "正式前转平均前进速度", 0.05, 20, 0.01, "计数/10ms"),
  parameter("L_12FDIFF", "正式前转目标差速", 0, 30, 0.01, "计数/10ms"),
  parameter("L_12PWM", "正式前转差速 PWM 上限", 1, 200, 1, "%"),
  parameter("L_12TMS", "正式前转找线时限", 100, 12000, 1, "ms"),
  parameter("L_ET120", "旧版固定前转角（VER≤18）", 1, 180, 0.05, "°"),
  parameter("L_12TURN", "旧版前转外轮速度（VER≤18）", 0.1, 20, 0.01, "计数/10ms"),
  parameter("L_12INNER", "旧版前转内轮速度（VER≤18）", 0, 15, 0.01, "计数/10ms"),
  parameter("L_12MAX", "差速上限", 1, 30, 0.01, "计数/10ms"),
  parameter("L_12RAMP", "每拍差速变化上限", 0, 50, 0.01, "计数/10ms"),
  parameter("L_12EASE", "每拍目标速度变化上限", 0, 20, 0.01, "计数/10ms"),
  parameter("L_12HOLD", "倒车前停稳确认时间", 10, 1000, 1, "ms"),
];
const ringParameters = [
  parameter("L_ERDEG", "绕环累计角", 30, 720, 1, "°"),
  parameter("L_ERENTRY", "入环转角", 0, 180, 1, "°"),
  parameter("L_ERSPEED", "环内低速", 0.1, 20, 0.1, "计数/10ms"),
  parameter("L_ERWIN", "环岛候选时间窗", 10, 3000, 1, "ms"),
  parameter("L_ERCNT", "环岛候选距离窗", 1, 5000, 1, "计数"),
  parameter("L_ERHOLD", "环岛候选确认时间", 10, 1000, 1, "ms"),
  parameter("L_ERSLOW", "环岛候选速度", 0, 20, 0.01, "计数/10ms"),
  parameter("L_EREXIT", "环岛出环速度", 0, 60, 0.01, "计数/10ms"),
  parameter("L_ERMAX", "环岛差速上限", 1, 30, 0.01, "计数/10ms"),
  parameter("L_ERRAMP", "环岛每拍差速变化上限", 0, 50, 0.01, "计数/10ms"),
  parameter("L_EREASE_R", "环岛候选每拍目标速度变化上限", 0, 20, 0.01, "计数/10ms"),
];
const crossParameters = [
  parameter("L_ECROSS", "斜穿十字纠偏上限", 0, 15, 0.05, "count/10ms"),
  parameter("L_EXWIN", "十字退出时间窗", 10, 3000, 1, "ms"),
  parameter("L_EXCNT", "十字退出距离窗", 1, 5000, 1, "计数"),
  parameter("L_EXHOLD", "十字退出见线时间", 10, 1000, 1, "ms"),
  parameter("L_EXSLOW", "斜穿十字速度", 0, 20, 0.01, "计数/10ms"),
  parameter("L_EXSPD", "正穿十字速度", 0, 60, 0.01, "计数/10ms"),
  parameter("L_EXEASE", "十字每拍目标速度变化上限", 0, 20, 0.01, "计数/10ms"),
  parameter("L_EXRAMP", "十字每拍差速变化上限", 0, 50, 0.01, "计数/10ms"),
];
const lineContextParameters = [
  parameter("L_EOMS", "直道偏移时间窗", 10, 3000, 1, "ms"),
  parameter("L_EOCNT", "直道偏移距离窗", 1, 5000, 1, "计数"),
  parameter("L_ELSPD", "普通丢线搜索速度", 0, 20, 0.01, "计数/10ms"),
  parameter("L_EOHOLD", "直道回中确认时间", 10, 1000, 1, "ms"),
];
const mapParameters = [
  parameter("M_CPM", "里程当量", 0.5, 200, 0.001, "计数/mm"),
  parameter("M_TRACK", "轮距", 30, 400, 1, "mm"),
  parameter("M_LD", "前视距离", 20, 600, 5, "mm"),
  parameter("M_KFF", "前馈权重", 0, 2, 0.05),
  parameter("M_KYAW", "偏航阻尼", 0, 0.5, 0.005),
  /* 这一项满偏的输出是 M_KPOS × 100，要和"差速限幅 = M_DIF × M_SPEED"对得上。
   * 0.15 时满偏 15，是限幅的两倍 —— 光电一看到线就无条件接管，
   * 一帧就能把转向从"左打满"翻成"右打满"（L05~L01 的反打）。
   * 经验值：M_KPOS ≈ M_DIF × M_SPEED / 150。 */
  parameter("M_KPOS", "光电横向修正（满偏=×100，别超过差速限幅）", 0, 1, 0.01),
  /* P 项的 D 增益。pos 换探头时会一帧跳 200，给 0.06 就是 12 计数，
   * 比整条差速限幅还大。取 M_KPOS 的 30~40%。 */
  parameter("M_KPD", "光电修正 D（抑制左右摆）", 0, 0.5, 0.005),
  /* 混合模式专用。光电模式没有航向基准，只能把偏航角速度积分成"转角"，
   * 到 00100 时反转回正；混合模式有地图切向，航向误差是绝对量，用这一项。 */
  parameter("M_KHD", "航向保持（混合模式）", 0, 1, 0.01),
  /* 急弯转不过来先动这个：目标速差 ≤ 速度 × M_DIF。
   * 调大 = 内轮反转更多、弯更紧；代价是刮擦打滑更狠。 */
  parameter("M_DIF", "差速限幅比（急弯转不过来就加大）", 0.5, 2.5, 0.05),
  /* 弯道限速系数：分区表判为弯道时速度乘它。0.55 × M_SPEED(6.0) = 3.3。
   * 以前这是"弯里丢线→降速"顺带压出来的，现在弯道不累计丢线，
   * 由这一项显式给出。 */
  parameter("M_CSPD", "弯道限速系数（0.55×基础速度）", 0.3, 1, 0.01),
  parameter("M_SPEED", "地图基础速度", 0, 40, 0.5, "计数/10ms"),
  /* 按路径曲率限速：v = sqrt(M_ALAT / κ_path)。调大 = 弯里更快。 */
  /* v=sqrt(M_ALAT/κ)：调【小】弯道更慢，调大弯道更快（开方关系，不是线性） */
  parameter("M_ALAT", "过弯横向加速度（小=更慢）", 10, 500, 5, "mm/s²"),
  parameter("M_SPEEDMIN", "弯道最低速度", 0, 10, 0.1, "计数/10ms"),
  parameter("M_OSCALE", "打滑修正", 0.3, 2, 0.01),
  parameter("R_SPEED", "环内速度", 0, 30, 0.5, "计数/10ms"),
  parameter("R_RADIUS", "环内跑圆半径", 100, 800, 10, "mm"),
  parameter("R_COOL", "出环冷却", 0, 120000, 1000, "ms"),
  parameter("R_TMO", "环内超时", 2000, 60000, 500, "ms"),
  parameter("R_STRAIGHT", "出环盲走", 0, 10000, 100, "ms"),
];

/* ---- 适配器 -------------------------------------------------------------- */

export const balance = {
  label: "BalanceCar",
  files: { mode3: "../../App/tracking/segmented/segmented_track.h" },
  /* VG6328A 透传：系统里是一个已配对的蓝牙 SPP／COM 口；BLE 直连也可试，
   * 三个 UUID 留空时自动匹配 Nordic UART 或 FFE0/FFE1。 */
  transports: {
    serial: { baudRate: 115200 },
    ble: { label: "低功耗蓝牙（BLE 透传）" },
  },
  channels: {
    angle: { label: "角度环", unit: "°" },
    speed: { label: "速度环", unit: "计数/10ms" },
    steering: { label: "转向环", unit: "计数/10ms" },
  },
  status: readStatus,
  write,
  sample,
  async command(api, text) {
    const match = /^SET\s+(\S+)\s+(\S+)\s*$/i.exec(text.trim());
    if (!match) {
      await api.send(text);
      return "命令已发送。";
    }
    const value = Number(match[2]);
    if (!Number.isFinite(value)) throw new Error("SET 的值必须是数值。");
    await api.configure({ [match[1]]: value });
    return "配置已写入并回读。";
  },
  /* 两级模式：先 PID / 循迹；循迹再选光电/地图/混合。 */
  workspaces: {
    primary: [
      { id: "pid", label: "PID 三环调参", hint: "只开平衡，不发车" },
      { id: "track", label: "循迹调参", hint: "光电 / 地图 / 混合 / 分段" },
    ],
    tracking: [
      { id: "photo", label: "光电", mode: 0, workspace: "photo", hint: "五路光电循迹" },
      { id: "map", label: "地图", mode: 1, workspace: "map", hint: "预建图开环循迹" },
      { id: "hybrid", label: "混合", mode: 2, workspace: "hybrid", hint: "地图 + 光电修正" },
      { id: "segmented", label: "分段", mode: 3, workspace: "segmented", hint: "环岛混合、急弯蠕动" },
    ],
    device: { label: "诊断", workspace: "device" },
  },
  guidance(values = {}, context = {}) {
    /* 页面和固件模式不一致时，第一句话就把它说清楚。
     * 2026-11-24 实车就是这样白跑两轮：页面在地图、固件还是 MODE 0，
     * 发车起来的是光电循迹，人却以为地图在控制。 */
    const want = { map: 1, hybrid: 2, segmented: 3 }[context.workspace];
    if (want !== undefined) {
      const have = Number(values.mapMode);
      if (Number.isFinite(have) && have !== want) {
        return "⚠ 固件当前是「" + (MODE_LABEL[have] ?? have) + "」，还没切到本页的「" +
          MODE_LABEL[want] + "」。车停稳后会自动补发 MODE；切换成功前「发车」会被拒绝。";
      }
    }
    if (values.runOn) {
      return "行驶中 · " + (values.modeText ?? "循迹") +
        (values.speedText ? " · 车速 " + values.speedText : "") +
        "。点「停车」软停并保持直立，或点「急停」立即断电。";
    }
    if (context.workspace === "device") {
      return values.balanceOn
        ? "诊断：平衡还开着；标定或保存参数前先关闭平衡。"
        : "诊断：查看状态和原始报文；标定需保持静止。";
    }
    if (context.workspace === "pid") {
      return values.balanceOn
        ? "PID 三环调参：平衡已开。看三环曲线；右上「参数」改 PID。"
        : "PID 三环调参：先点顶部「开启平衡」；这一模式不发车。";
    }
    if (context.workspace === "map") {
      return values.balanceOn
        ? "地图循迹：可先点起点；CALGYRO 需先关闭平衡。"
        : "地图循迹：发车前可先做 CALGYRO；发车会自动开平衡。";
    }
    if (context.workspace === "hybrid") {
      return values.balanceOn
        ? "混合循迹：可先点起点；光电只做修正；CALGYRO 需先关闭平衡。"
        : "混合循迹：发车前可先做 CALGYRO；发车会自动开平衡。";
    }
    if (want === 3) return "分段循迹：选好方向，再点赛道线设置起点和航向。";
    return values.balanceOn
      ? "光电循迹：确认光电、偏差和修正项，点「发车」。"
      : "光电循迹：发车会自动开启平衡。";
  },
  setTrackMode(api, mode) {
    return setMode(api, mode);
  },
  panels: [
    {
      label: "安全", position: "topbar", slot: "device", workspaces: ["*"], modules: {
        estop: { type: "button", label: "急停", stop: true, run: emergencyStop },
      },
    },
    {
      label: "平衡", position: "topbar", slot: "mode", workspaces: ["*"], modules: {
        row: {
          /* 三个按钮排一行：开启平衡 / 陀螺仪校准 / 恢复固件默认值 */
          type: "stack", columns: 3, modules: {
            balance: {
              type: "toggle", label: "开启平衡", bind: "balanceOn",
              labelOf: (v) => v ? "停止平衡" : "开启平衡",
              motion: true,
              title: "关闭平衡会立即停电机；发车/停车开关会一起复位。",
              run: setBalance,
            },
            /* 陀螺仪校准放在顶栏：PID 页也要能用，所以不能只挂在循迹页 */
            calgyro: {
              type: "button", label: "陀螺仪校准",
              enabledWhen: (v) => !v.balanceOn && !v.runOn,
              title: "关闭平衡并保持静止约 1 秒",
              run: calibrateGyro,
            },
            /* 恢复固件默认值：烧录后 Flash 里的旧记录会盖掉新默认值，
             * 这个按钮就是用来把握住"新固件到底生效了没有"。
             * 会覆盖 Flash，所以必须有平衡关闭、未循迹两个前提。 */
            defaults: {
              type: "button", label: "恢复固件默认值",
              enabledWhen: (v) => !v.balanceOn && !v.runOn,
              title: "把固件里编译的默认参数写回设备并存进 Flash（会覆盖当前参数）",
              run: loadFirmwareDefaults,
            },
          },
        },
      },
    },
    {
      label: "发车", position: "topbar", slot: "mode",
      workspaces: ["photo", "map", "hybrid", "segmented"], modules: {
        run: {
          type: "toggle", label: "发车", bind: "runOn",
          labelOf: (v) => v ? "停车" : "发车",
          motion: true,
          title: "发车会自动开启平衡；停车只退出循迹，平衡仍保持。",
          record: (result) => Boolean(result?.started),
          run: (api, on) => on ? startRun(api) : stopRun(api),
        },
      },
    },
    {
      label: "PID 三环调参", workspace: "pid", view: "live",
      columns: 3, rows: "minmax(0,1fr)", modules: {
        charts: {
          type: "stack", fill: true, span: 2, modules: {
            angle: { type: "curve", channel: "angle" },
            speed: { type: "curve", channel: "speed" },
            steering: { type: "curve", channel: "steering" },
          },
        },
        side: {
          type: "stack", card: true, fill: true, span: 1, label: "姿态与输出", modules: {
            stats: {
              type: "table", label: "实时", rows: [
                { label: "倾角", source: "pitchText" },
                { label: "角速度", source: "yawRateText" },
                { label: "平衡", source: "balanceText" },
                { label: "运行", source: "runText" },
              ],
            },
            left: { type: "bar", label: "左电机", source: "leftMotor", min: -100, max: 100, unit: "%" },
            right: { type: "bar", label: "右电机", source: "rightMotor", min: -100, max: 100, unit: "%" },
            note: { type: "note", text: "PID 三环调参只开平衡，不发车；右上「参数」改 PID。" },
          },
        },
      },
    },
    {
      label: "PID 参数", workspace: "pid", view: "params", columns: 2, modules: {
        balance: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "平衡环", wide: false, parameters: balanceParameters },
        speed: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "速度与转向环", wide: false, parameters: speedParameters },
      },
    },
    {
      label: "光电循迹", workspace: "photo", view: "live",
      columns: 3, rows: "minmax(0,1fr)", modules: {
        side: {
          type: "stack", card: true, fill: true, span: 1, modules: {
            /* 五路光电：五个并排的小格，● 亮 = 该路看到黑线 */
            leds: {
              type: "stack", columns: 5, modules: {
                led0: { type: "bar", label: "1", source: "s0", min: 0, max: 1 },
                led1: { type: "bar", label: "2", source: "s1", min: 0, max: 1 },
                led2: { type: "bar", label: "3", source: "s2", min: 0, max: 1 },
                led3: { type: "bar", label: "4", source: "s3", min: 0, max: 1 },
                led4: { type: "bar", label: "5", source: "s4", min: 0, max: 1 },
              },
            },
            linePos: { type: "bar", label: "光电偏差", source: "linePos", min: -100, max: 100 },
            seg: { type: "value", label: "当前路段", source: "segText" },

            state: {
              type: "table", label: "循迹", rows: [
                { label: "光电", source: "photoBitsText" },
                { label: "偏差", source: "linePos" },
                { label: "状态", source: "lineStateText" },
                { label: "车速", source: "speedText" },
                { label: "转向", source: "steerText" },
              ],
            },
            terms: {
              type: "table", label: "修正项", rows: [
                { label: "误差", source: "errText" },
                { label: "比例 P", source: "pTermText" },
                { label: "微分 D", source: "dTermText" },
                { label: "偏航 Y", source: "yTermText" },
                { label: "航向 H", source: "hTermText" },
              ],
            },
            note: { type: "note", text: "发车前确认偏差方向；偏差左负右正。" },
          },
        },
        charts: {
          type: "stack", fill: true, span: 2, modules: {
            steering: { type: "curve", channel: "steering" },
            speed: { type: "curve", channel: "speed" },
            angle: { type: "curve", channel: "angle" },
          },
        },
      },
    },
    {
      label: "光电参数", workspace: "photo", view: "params", columns: 1, modules: {
        tracking: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "普通循迹", parameters: [...trackingParameters, ...lineContextParameters] },
        elements: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "90°弯与光电表开关", parameters: elementParameters },
        corner120: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "120°弯", parameters: corner120Parameters },
        cross: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "十字", parameters: crossParameters },
        ringParams: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "环岛",
          parameters: [...ringParameters, ...mapParameters.filter((item) => item.key.startsWith("R_"))] },
      },
    },
    {
      label: "地图循迹", workspace: "map", view: "live",
      columns: 3, rows: "minmax(0,1fr)", modules: {
        side: {
          type: "stack", card: true, fill: true, span: 1, modules: {
            /* 三个按钮横着并排 */
            controls: {
              type: "stack", columns: 3, modules: {
                track: {
                  type: "toggle", label: "小赛道", bind: "track", initial: false, local: true, enabledWhen: (v) => !v.runOn,
                  labelOf: (v) => "当前赛道：" + (v ? "小赛道" : "主赛道"), run: switchTrack,
                },
                direction: {
                  type: "toggle", label: "顺时针", initial: false, local: true,
                  labelOf: (v) => "当前方向：" + (v ? "顺时针" : "逆时针"), run: selectDirection,
                },
              },
            },
            seg: { type: "value", label: "当前路段", source: "segText" },
            state: {
              type: "table", label: "地图状态", rows: [
                { label: "路径", source: "mapPathText" },
                { label: "前视点", source: "lookText" },
                { label: "位姿", source: "poseText" },
                { label: "方向检查", source: "mapCheckText" },
              ],
            },
            output: {
              type: "table", label: "控制器输出", rows: [
                { label: "转向", source: "mapSteerText" },
                { label: "速度", source: "mapSpeedText" },
                { label: "曲率", source: "mapCurveText" },
              ],
            },
            note: { type: "note", text: "点地图中心线摆位；方向只改朝向，不影响点图。CALGYRO 需关闭平衡并静止。" },
          },
        },
        map: { ...map, span: 2, wide: false },
      },
    },
    {
      label: "地图参数", workspace: "map", view: "params", columns: 1, modules: {
        mapParams: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "地图与环岛参数", parameters: mapParameters },
      },
    },
    {
      label: "混合循迹", workspace: "hybrid", view: "live",
      columns: 3, rows: "minmax(0,1fr)", modules: {
        side: {
          type: "stack", card: true, fill: true, span: 1, modules: {
            /* 三个按钮横着并排 */
            controls: {
              type: "stack", columns: 3, modules: {
                track: {
                  type: "toggle", label: "小赛道", bind: "track", initial: false, local: true, enabledWhen: (v) => !v.runOn,
                  labelOf: (v) => "当前赛道：" + (v ? "小赛道" : "主赛道"), run: switchTrack,
                },
                direction: {
                  type: "toggle", label: "顺时针", initial: false, local: true,
                  labelOf: (v) => "当前方向：" + (v ? "顺时针" : "逆时针"), run: selectDirection,
                },
              },
            },
            /* 五路光电：五个并排的小格，● 亮 = 该路看到黑线 */
            leds: {
              type: "stack", columns: 5, modules: {
                led0: { type: "bar", label: "1", source: "s0", min: 0, max: 1 },
                led1: { type: "bar", label: "2", source: "s1", min: 0, max: 1 },
                led2: { type: "bar", label: "3", source: "s2", min: 0, max: 1 },
                led3: { type: "bar", label: "4", source: "s3", min: 0, max: 1 },
                led4: { type: "bar", label: "5", source: "s4", min: 0, max: 1 },
              },
            },
            linePos: { type: "bar", label: "光电偏差", source: "linePos", min: -100, max: 100 },
            seg: { type: "value", label: "当前路段", source: "segText" },

            state: {
              type: "table", label: "循迹", rows: [
                { label: "光电", source: "photoBitsText" },
                { label: "偏差", source: "linePos" },
                { label: "状态", source: "lineStateText" },
                { label: "车速", source: "speedText" },
                { label: "转向", source: "steerText" },
              ],
            },
            mapState: {
              type: "table", label: "地图", rows: [
                { label: "路径", source: "mapPathText" },
                { label: "前视点", source: "lookText" },
                { label: "方向检查", source: "mapCheckText" },
              ],
            },
            note: { type: "note", text: "点地图中心线摆位；光电只做修正。CALGYRO 需关闭平衡并静止。" },
          },
        },
        /* 右侧只放地图，和「地图循迹」页保持一致（不再带转向环曲线） */
        right: {
          type: "stack", fill: true, span: 2, rows: "minmax(0,1fr)", modules: {
            map: { ...map, wide: false },
          },
        },
      },
    },
    {
      label: "混合参数", workspace: "hybrid", view: "params", columns: 2, modules: {
        tracking: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "循迹参数", wide: false, parameters: trackingParameters },
        mapParams: { type: "parameters", enabledWhen: (v) => !v.runOn, label: "地图与环岛参数", wide: false, parameters: mapParameters },
      },
    },
    {
      label: "分段循迹", workspace: "segmented", view: "live",
      columns: 3, rows: "minmax(0,1fr)", modules: {
        side: {
          type: "stack", card: true, span: 1, modules: {
            direction: {
              type: "toggle", label: "顺时针", initial: false, local: true, enabledWhen: (v) => !v.runOn,
              labelOf: (v) => "当前方向：" + (v ? "顺时针" : "逆时针"), run: selectDirection,
            },
            state: {
              type: "table", label: "循迹", rows: [
                { label: "阶段", source: "mode3Phase" },
                { label: "光电段", source: "mode3Segment" },
                { label: "位图", source: "photoBitsText" },
                { label: "车速", source: "speedText" },
                { label: "转向", source: "steerText" },
                { label: "弯型与转角", source: "mode3Turn" },
              ],
            },
            handoff: {
              type: "table", label: "交接与定位", rows: [
                { label: "距交接点／确认", source: "mode3Edge" },
                { label: "横向／航向误差", source: "mode3Pose" },
                { label: "转弯轮速／俯仰角速度", source: "mode3Brake" },
                { label: "退出原因", source: "mode3Reason" },
              ],
            },
          },
        },
        right: {
          type: "stack", fill: true, span: 2, rows: "minmax(0,1fr)", modules: {
            map: { ...segmentedMap, wide: false },
          },
        },
      },
    },
    {
      label: "分段循迹参数", workspace: "segmented", view: "params", columns: 2,
      modules: Object.fromEntries([
        ["H3_", "历史混合段"], ["O3_", "直道、候选、找线与出弯"],
        ["O390_", "90° 近原地转向"], ["O312_", "120° 近原地转向"],
        ["P3_", "光电定位与交接"],
      ].map(([prefix, label]) => [prefix, {
        type: "parameters", inline: true, enabledWhen: (v) => v.mapMode === 3 && !v.runOn, label,
        parameters: mode3Parameters.filter(({ key }) => key.startsWith(prefix)),
      }])),
    },
    {
      label: "诊断", workspace: "device", columns: 3, rows: "minmax(0,1fr)", modules: {
        left: {
          type: "stack", fill: true, span: 2, rows: "auto minmax(0,1fr)", modules: {
            status: { type: "status", label: "设备状态" },
            console: { type: "console", label: "原始报文", open: true },
          },
        },
        side: {
          type: "stack", card: true, fill: true, span: 1, label: "维护", modules: {
            /* 一眼确认「现在跑的这套参数是新固件的默认值，还是 Flash 里的旧记录」 */
            source: {
              type: "table", label: "参数来源", rows: [
                { label: "来自", source: "paramSourceText" },
                { label: "记录版本", source: "paramVersionText" },
              ],
            },
            /* 每跑完一圈固件会用「路径长 / 本圈推算里程」自动修正 M_OSCALE。
             * 这里显示当前值和上一圈实测比例：1.000 = 里程已经准了，
             * 明显偏离 1 说明这一圈是靠自动校准救回来的。 */
            odom: {
              type: "table", label: "里程校准（每圈自动）", rows: [
                { label: "M_OSCALE 当前值", source: "mapOscaleText" },
                { label: "上一圈实测 路径长/推算里程", source: "mapCalibText" },
              ],
            },
            /* 混合模式"看得到线 / 丢线多少"一眼可见：丢线不是故障，
             * 超过 1000mm 才停，别再让人以为"卡住了"。 */
            hybrid: {
              type: "table", label: "混合模式光电", rows: [
                { label: "当前分区", source: "mapZoneText" },
                { label: "分区判据（位掩码）", source: "mapZoneBitsText" },
                { label: "光电修正", source: "mapCorrectText" },
                { label: "线的状态", source: "mapLostText" },
                { label: "丢线找线", source: "mapFindText" },
                { label: "地标识别", source: "mapLmKindText" },
                { label: "上次地标修正量", source: "mapLmText" },
              ],
            },
            diagnostics: { type: "diagnostics", label: "通信诊断" },
            zero: {
              type: "button", label: "零点标定",
              enabledWhen: (v) => !v.balanceOn && !v.runOn,
              title: "关闭平衡且静止时把当前姿态设为 0°",
              run: calibrateZero,
            },
            note: { type: "note", text: "标定需关闭平衡并保持静止；原始报文可折叠。" },
          },
        },
      },
    },
  ],
};
