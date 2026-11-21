import { advertised, carDefaults, expect, fields, help, literal, withoutComments } from "./car-protocol.mjs";

function balanceReport(data) {
  return { running: data.EN === "1" || data.RUN !== "0", rows: [
    ["工作状态", data.EN === "1" ? "平衡已开启" : "平衡已停止"],
    ["循迹状态", ({ 0: "关闭", 1: "起步", 2: data.STA === "1" ? "丢线" : "循迹中", 3: "停止" })[data.RUN]],
    ["倾角", data.P && data.P + "°"],
    ["左右轮速", data.SL != null && data.SR != null ? data.SL + " / " + data.SR + " 计数/10 ms" : undefined],
    ["速度目标", data.SP && data.SP + " 计数/10 ms"],
    ["探头位图", data.B && "0x" + data.B],
    ["电机输出", data.PL != null && data.PR != null ? data.PL + " / " + data.PR + " %" : undefined],
    ["停机原因", ({ 0: "—", 1: "手动停止", 2: "倾角超限", 3: "IMU 失联", 4: "电机堵转" })[data.WHY] ?? data.WHY],
  ] };
}

async function balanceStatus({ ask, memory }) {
  for (let attempt = 0; attempt < 2 && !memory.legacyStatus; attempt++) {
    const line = await ask("STATUS", (reply) => {
      if (help(reply)) return reply;
      if (!reply.startsWith("STATUS ")) return;
      const data = fields(reply);
      if (/^[01]$/.test(data.EN) && /^[0-3]$/.test(data.RUN)) return reply;
    });
    if (!help(line)) return balanceReport(fields(line));
    memory.legacyStatus = !advertised(line, "STATUS");
  }

  const prefixes = ["PHOTO RAW=", "IMU ST=", "IMU A=", "ATT P=", "ENC L=", "BAL EN=", "OUT L=", "LINE EN="];
  const report = [];
  return ask("GET", (line) => {
    if (line.startsWith(prefixes[0])) report.length = 0;
    if (!line.startsWith(prefixes[report.length])) return;
    report.push(fields(line));
    if (report.length !== prefixes.length) return;
    const [photo, , , attitude, wheels, balance, output, tracking] = report;
    if (!/^[01]$/.test(balance.EN) || !/^[0-3]$/.test(tracking.RUN)) {
      throw new Error("BalanceCar 的 GET 回执不完整。");
    }
    return balanceReport({ ...balance, ...tracking, P: attitude.P, SL: wheels.SL, SR: wheels.SR,
      PL: output.L, PR: output.R, B: photo.M });
  });
}

const balanceKeys = {
  A_KP: "angle_kp", A_KI: "angle_ki", A_KD: "angle_kd", A_IMAX: "angle_integral_max",
  A_OFFSET: "angle_out_offset", A_SOFT: "angle_out_soft_zone",
  S_KP: "speed_kp", S_KI: "speed_ki", S_KD: "speed_kd", S_IMAX: "speed_integral_max",
  TURN: "turn_kp", T_KI: "turn_ki", T_KD: "turn_kd",
  FALL: "fall_angle_deg", PZERO: "pitch_zero_deg", PSIGN: "pitch_sign", PAXIS: "pitch_axis",
};
const trackingKeys = {
  L_KP: "kp", L_KD: "kd", L_KDYAW: "kd_yaw", L_POSA: "pos_alpha", L_DA: "d_alpha", L_DEAD: "pos_dead",
  L_STEERMAX: "steer_max", L_RAMP: "steer_ramp", L_BASE: "speed_base", L_STRAIGHT: "speed_straight",
  L_STRAIGHTMS: "straight_ms", L_LOSTMS: "lost_ms", L_SEARCH: "search_steer",
  L_SEARCHMS: "search_timeout_ms", L_STARTMS: "start_ramp_ms", L_STOPMS: "stop_ramp_ms",
};

function setCommands(text, prefix, keys) {
  const source = withoutComments(text);
  return Object.entries(keys).map(([key, field]) => {
    const match = source.match(new RegExp("^\\s*" + prefix + "\\." + field + "\\s*=\\s*([^;]+);", "m"));
    return "SET " + key + " " + literal(match?.[1], field, false);
  });
}

export const balance = {
  ...carDefaults,
  label: "BalanceCar",
  charts: {
    angle: { label: "角度环", unit: "°" },
    speed: { label: "速度环", unit: "计数/10 ms" },
    steering: { label: "转向环", unit: "计数/10 ms" },
  },
  files: { params: "../../App/param.c", tracking: "../../App/line_track.c" },
  status: balanceStatus,
  actions: [
    { label: "开启平衡", motion: true, run: (api) => expect(api, "ENABLE", "OK ENABLE") },
    { label: "停止平衡", stop: true, run: (api) => expect(api, "\r\nDISABLE", "OK DISABLE") },
    { label: "开始循迹", motion: true, record: true, run: (api) => expect(api, "START", "OK START") },
    { label: "停止循迹", run: (api) => expect(api, "STOP", "OK STOP ", true) },
    { label: "下发配置", wide: true, async run(api) {
      const data = await api.sources();
      const commands = [...setCommands(data.params, "g_params", balanceKeys),
        ...setCommands(data.tracking, "s_p", trackingKeys)];
      let applied = 0;
      try {
        for (const command of commands) {
          api.progress("正在下发配置 " + (applied + 1) + " / " + commands.length);
          await expect(api, command, "OK SET");
          applied++;
        }
      } catch (error) {
        if (error.name === "AbortError") throw error;
        throw new Error("已确认 " + applied + " 项。 " + error.message);
      }
      return "已确认 " + applied + " 项配置。";
    } },
  ],
};
