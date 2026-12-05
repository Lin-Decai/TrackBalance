export const mode3Parameters = [
  ["H3_CPM", "编码器里程当量", 0.001, "计数/mm"],
  ["H3_OSCALE", "混合段里程缩放", 0.001, ""],
  ["H3_TRACK", "有效轮距", 1, "mm"],
  ["H3_LD", "前视距离上限", 1, "mm"],
  ["H3_KFF", "地图前馈", 0.001, ""],
  ["H3_ALAT", "横向加速度预算", 1, "mm/s²"],
  ["H3_MIN", "曲率限速的速度下限", 0.001, "计数/10ms"],
  ["H3_KYAW", "偏航阻尼", 0.001, ""],
  ["H3_KPOS", "直道光电比例", 0.001, ""],
  ["H3_KPD", "直道光电微分", 0.001, ""],
  ["H3_CSPD", "弯道速度比例", 0.001, ""],
  ["H3_CPK", "相切点／辅助区纠偏", 0.001, ""],
  ["H3_KPOSE", "光电位姿融合", 0.001, ""],
  ["H3_SPEED", "地图基础速度", 0.001, "计数/10ms"],
  ["H3_KHD", "回中后的航向保持", 0.001, ""],
  ["H3_CTHOLD", "混合直道回正低速保持", 1, "ms"],
  ["H3_CTPWM", "混合直道回正差速 PWM 上限", 0.1, "%"],
  ["H3_PREMM", "进光电前减速距离", 1, "mm"],
  ["H3_PRESPD", "进光电前蠕动速度", 0.01, "计数/10ms"],
  ["H3_DIF", "目标差速比例上限", 0.001, ""],
  ["H3_RAMP", "混合接管起步斜坡", 1, "ms"],
  ["H3_UP", "混合加速斜率", 0.01, ""],
  ["H3_DN", "混合减速斜率", 0.01, ""],
  ["O3_SPEED", "直道蠕动速度", 0.001, "计数/10ms"],
  ["O3_OFFSPD", "直道偏线速度比例", 0.01, ""],
  ["O3_UP", "每拍蠕动加速量", 0.01, "计数/10ms"],
  ["O3_I", "低速积分倾角上限", 0.01, "°"],
  ["O3_OVR", "快速减速的超速余量", 0.01, "计数/10ms"],
  ["O3_KP", "光电纠偏增益", 0.001, ""],
  ["O3_HKP", "中线航向回正增益", 0.01, ""],
  ["O3_KYAW", "光电段偏航阻尼", 0.001, ""],
  ["O3_DIFF", "普通纠偏差速上限", 0.001, "计数/10ms"],
  ["O3_PWM", "普通纠偏 PWM 上限", 1, "%"],
  ["O3_CSPD", "候选观察速度", 0.001, "计数/10ms"],
  ["O3_CWIN", "分裂候选观察时限", 1, "ms"],
  ["O3_CHOLD", "分裂候选中线确认时间", 1, "ms"],
  ["O3_GAP", "丢线确认时间", 1, "ms"],
  ["O3_LBACK", "丢线短退速度", 0.01, "计数/10ms"],
  ["O3_LBMS", "丢线短退时间", 1, "ms"],
  ["O3_SPWM", "原地找线差动 PWM", 1, "%"],
  ["O3_SANGLE", "找线转角门槛", 1, "度"],
  ["O3_SMS", "单向搜索时限", 1, "ms"],
  ["O3_RSPD", "恢复找线平均速度", 0.01, "计数/10ms"],
  ["O3_RDIFF", "恢复找线目标差速", 0.01, "计数/10ms"],
  ["O3_RPWM", "恢复找线差速 PWM 上限", 1, "%"],
  ["O3_RANGLE", "恢复找线换向角", 1, "度"],
  ["O3_RMS", "恢复找线单方向时限", 1, "ms"],
  ["O3_LOCK", "弯后重复识别锁定时间", 1, "ms"],
  ["P3_CPM", "光电段编码器里程当量", 0.001, "计数/mm"],
  ["P3_OSCALE", "光电段净里程缩放", 0.001, ""],
  ["P3_LAT", "横向位置修正增益", 0.001, ""],
  ["P3_YAW", "居中航向修正增益", 0.001, ""],
  ["P3_FIX", "弯道地标位置修正比例", 0.001, ""],
  ["P3_ANCHOR", "弯道地标最大位置误差", 1, "mm"],
  ["P3_HEADING", "定位与交接航向容差", 1, "度"],
  ["P3_HDOFF", "交接中点交接航向容差", 1, "度"],
  ["P3_EDGE", "交接中点交接观察窗口", 1, "mm"],
  ["P3_LATMAX", "交接中点横向容差", 1, "mm"],
  ["P3_HOLD", "交接中点连续确认时间", 1, "ms"],
  ["P3_OVER", "交接中点最大可越过距离", 1, "mm"],
  ["P3_WAIT", "交接中点最大等待时间", 1, "ms"],
  ["O390_PWM", "直角转弯差动 PWM", 1, "%"],
  ["O390_BACK", "找回直角时的低速回退速度", 0.01, "计数/10ms"],
  ["O390_BMS", "直角回退找角点最长时间", 1, "ms"],
  ["O390_ANG", "直角转弯目标偏航角", 1, "度"],
  ["O390_TMO", "前转最长时间", 1, "ms"],
  ["O312_PWM", "折返弯差动 PWM", 1, "%"],
  ["O312_ANG", "120° 确认后最大找线角", 1, "度"],
  ["O312_TMO", "120° 确认后找线时限", 1, "ms"],
].map(([key, label, step, unit]) => ({ key, label, step, unit }));

const mode3Domains = {
  M3_SIGNED: { allowFraction: true },
  M3_MAG: { min: 0, allowFraction: true },
  M3_POS: { min: Number.MIN_VALUE, allowFraction: true },
  M3_MS: { min: 0, max: 16777215, allowFraction: false },
  M3_PWM: { min: 0, max: 100, allowFraction: true },
};

export function applyMode3Defaults(header) {
  if (typeof header !== "string") throw new Error("缺少 MODE 3 固件参数定义。");
  const source = header.replace(/\\\r?\n/g, " ");
  const readMacro = (name) => {
    const match = source.match(new RegExp("^\\s*#define[ \\t]+" + name + "\\(([^)]+)\\)[ \\t]*(.*)$", "m"));
    if (!match) throw new Error("找不到固件宏 " + name + "。");
    const args = (text) => text.split(",").map((value) => value.trim());
    return {
      parameters: args(match[1]),
      calls: [...match[2].matchAll(/\b(P|MODE3_TURN_PARAMS)\(([^()]+)\)/g)]
        .map(([, macro, values]) => [macro, args(values)]),
    };
  };
  const turns = readMacro("MODE3_TURN_PARAMS");
  const definitions = new Map();
  for (const [macro, args] of readMacro("MODE3_PARAMS").calls) {
    if (macro === "P") {
      const [key, value, domain] = args;
      definitions.set(key, { value, domain });
    } else {
      const bindings = new Map(turns.parameters.map((param, i) => [param, args[i]]));
      for (const [, [pattern, value, domain]] of turns.calls) {
        const [prefix, suffix] = pattern.split(/\s*##\s*/);
        definitions.set(bindings.get(prefix) + suffix, { value: bindings.get(value) ?? value, domain });
      }
    }
  }
  const defaults = mode3Parameters.map(({ key }) => {
    const definition = definitions.get(key);
    const value = definition ? Number(definition.value.replace(/[fF]$/, "")) : NaN;
    const domain = mode3Domains[definition?.domain];
    if (!Number.isFinite(value) || !domain) throw new Error("Invalid firmware parameter " + key);
    return { defaultValue: value, ...domain };
  });
  mode3Parameters.forEach((parameter, i) => Object.assign(parameter, defaults[i]));
}
