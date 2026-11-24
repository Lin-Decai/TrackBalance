#include "param.h"

AppParams g_params;

void Param_Init(void)
{
    /* 角度环 100Hz（与江协参考一致：TIM 10ms 触发一次）。 */
    g_params.control_period_ms = 10U;

    /* 必须 <= app_config.h 的 MOTOR_DUTY_MAX，否则 Motor_Set 会被更小的宏再钳一次。 */
    g_params.motor_duty_max = 100.0f;
    /* 2026-11-17 按用户要求由 90 收紧到 64。 */
    g_params.fall_angle_deg = 64.0f;

    /* ---- 2026-11-18 整定结果（直立环 + 速度环 + 死区补偿）----
     * 直立环临界值 P=5/D=15，按 0.6 倍退：P=3 / D=9。
     * 本车静摩擦门槛约 55%，用 OutOffset=43 把死区压到可接受范围。 */
    g_params.angle_kp = 3.0f;   /* 2026-11-24 排查：先回到原始值 */   /* 2026-11-24 加滤波后实测：3.0/3.3/3.6/4.0 -> 4.3/4.3/3.5/4.1 */
    g_params.angle_ki = 0.0f;
    g_params.angle_kd = 9.0f;
    g_params.angle_integral_max = 600.0f;   /* ErrorIntMax，Ki=0 时不起作用 */
    g_params.angle_out_offset = 43.0f;      /* 静摩擦补偿 */
    g_params.angle_out_soft_zone = 0.0f;    /* 保留实车基线，蓝牙 A_SOFT 可开启渐入 */

    g_params.speed_kp = 0.6f;
    g_params.speed_ki = 0.015f;
    g_params.speed_kd = 0.0f;
    g_params.speed_integral_max = 100.0f;   /* ErrorIntMax */
    g_params.speed_out_max = 8.0f;  /* 目标倾角限幅，恢复成能用的 8 度 */         /* 目标倾角限幅（度） */
    /* 位置环：速度环只能把速度拉到 0，位置没有任何项约束，
     * 实测会以 30~50mm/s 慢速游走。加这一层把累计位移拉回 0。
     * 初值保守，靠 SET POS_KP / POS_KD 现场调。 */
    g_params.pos_kp = 0.0f;   /* 2026-11-24：实物验证不可用（数据好看但使能即冲），默认关闭 */
    g_params.pos_kd = 0.100f;

    /* 转向环：初始关闭，之后在线整定。 */
    /* 2026-11-20：循迹差速改由 TurnPID 闭环执行，转向环必须使能。 */
    g_params.turn_kp = 2.5f;      /* 2026-11-24 决定：恢复 11-21 的值，先保证能跑完 */
    g_params.turn_ki = 0.3f;
    g_params.turn_kd = 0.0f;
    g_params.turn_integral_max = 20.0f;
    /* 差速限幅（counts/10ms）。原来是 50 —— 直道上 steer≤9 从不触发，
     * 一到快弯打滑就炸：日志 2026-11-24-194448 L04 处 TUR 顶到 ±50、
     * SL=12/SR=44、PL=-85/PR=-35，两轮被反向甩开，越甩越打滑。
     * 按 md/PID_TUNING_NOTES.md 第 5 节的判据，T_MAX 必须让内轮占空比
     * 保持在启动门槛（约 55%）以上：平均 60% 时最多 10，所以取 12。
     * 地图给的 steer 上限是 speed×MAP_DIF_RATIO（速度 10 时约 13），
     * 12 基本够用，又不会把打滑扰动放大成甩尾。 */
    g_params.turn_out_max = 12.0f;

    /* 轴向默认按「X 为车头前后轴、Z 向上」：俯仰取 ax。 */
    g_params.pitch_axis = 0U;

    /* 2026-11-18 第三次标定：机械中值 0.7°（用户现场整定）。 */
    g_params.pitch_zero_deg = 0.7f;
    g_params.pitch_sign = 1.0f;
    /* 俯仰轴陀螺零偏：默认 0，上电后扶正静止发 CALGYRO 自动标定。
     * 江协参考程序里那句 `GY -= 16;` 就是干这个的，我们做成可标定。 */
    g_params.gyro_bias_dps = 0.0f;
    g_params.yaw_bias_dps = 0.0f;   /* CALGYRO 一起标定 */

    g_params.target_speed = 0.0f;

    /* ---- 预建图循迹 ----
     * map_cpm 必须实测：手推车走 1000mm，读编码器累计计数，
     * cpm = 计数 / 1000。它同时出现在位姿积分和转向换算两处。 */
    /* 2026-11-22 实测标定：手推 1470mm，剔掉一次明显推短的 4905 后
     * 取 5084/5024/4964/5014/5014/4974，平均 5012.3 -> 3.410 counts/mm
     * （标准差 0.78%，3 米赛道累积误差约 ±23mm）。中位数法得 3.411，一致。 */
    /* 环内纯陀螺开环。半径由 速差 = v·W/R 随速度自动缩放，改速度不改轨迹。 */
    g_params.ring_speed = 8.0f;
    /* 环内跑圆半径【设定值】mm。这是控制量，不是几何尺寸：
     *   速差 = 速度 × 轮距 / R  ->  R 越小，转向越急、实际圆越小。
     * 速度不影响圆的大小（走多远和转多少同时变，约掉了），只影响一圈的时间。
     *
     * 2026-11-22 实车二分法结果（速度 8）：
     *   150 太小、300 偏外、240 刚好  <- 最终取值
     * 曾把 400 当成"更紧"（方向理解反了），车直接跑到环岛外面。 */
    g_params.ring_radius_mm = 240.0f;
    /* R=240mm 时一圈约 1.5m，速度 8 计数/10ms(235mm/s) 需要约 6.4s，
     * 留一倍余量防止死区导致跑不完 */
    g_params.ring_timeout_ms = 20000U;
    /* 出环后 30 秒内不再识别环岛：否则跑完一圈回到同一个 Y 口会立刻再进 */
    g_params.ring_cool_ms = 30000U;
    /* 跑完 360° 后先盲走直行 3 秒，把车带离 Y 口再恢复感知 */
    g_params.ring_straight_ms = 3000U;

    /* ---- 预建图循迹（map_track）---- */
    g_params.map_cpm = 3.410f;
    /* 打滑修正：实际距离 / 推算距离。
     * 手推标定的 M_CPM=3.41 是"轮子转多少 = 走多远"的无打滑值；
     * 但车自己跑时，平衡修正 + 差速刮擦让轮子大量空转。
     * 2026-11-23 实测：地图跑完直道时车实际只走了一半 -> 0.50。 */
    g_params.map_oscale = 0.50f;
    /* 2026-11-22 实测：轮距 195mm（左右轮接地点中心距）。 */
    g_params.map_track_mm = 195.0f;
    /* 前视距离 200mm：Ld=80 时小偏差就会算出超大曲率，请求量超限幅 8 倍。 */
    g_params.map_ld_mm = 200.0f;
    /* 1.0 = 不再缩放：pure-pursuit 算出来的速差本身就有几何意义。
     * 之前设 0.1（为了混合模式压低地图权重）会把正常转向砍掉 90%，
     * 实测 κ 顶到上限时 steer 只有 -0.2，车该拐不拐直直冲出赛道。 */
    g_params.map_kff = 1.0f;
    /* 地图模式的偏航阻尼（对应光电的 L_KDYAW）。0 = 关闭。 */
    g_params.map_kyaw = 0.06f;
    g_params.map_kpos = 0.15f;
    /* 位姿修正：pos=50 时每拍移 5mm，几拍收敛，不会跳变 */
    g_params.map_kpose = 0.10f;
    /* 2026-11-24 实测回退：直道 10 会失控。
     * 日志 2026-11-24-195236 起步 3 秒内 SL/SR 冲到 96/106（约 3m/s）、
     * PL/PR 顶 -100；同期角度环目标只有 1.5° 而实际被压在 6.6°，稳差 5°，
     * 角度环饱和 → 速度环把倾角目标打到 S_MAX → 越趴越低越跑越快。
     * 之前所有能跑的记录都在 4.2~6（122~174mm/s），而 A_KP/A_KD/A_OFFSET
     * 全是在低速下标定的（55% 静摩擦门槛 + 43% 硬补偿），高速压不住。
     * 要提速必须先把角度环在高速下重新整定，那是另一件事。 */
    g_params.map_speed = 6.0f;

    /* ---- 按路径几何曲率限速：v_max = sqrt(M_ALAT / κ_path) ----
     * v 和 M_ALAT 是【开方】关系，而且 M_ALAT 在分母的相反侧：
     *   M_ALAT 变小 → 弯道更慢；M_ALAT 变大 → 弯道更快。
     *
     * 路径实测（kFull 按 300mm 窗口统计）：半径中位数 410mm，25% 分位 270mm，
     * 最紧 146mm —— 直角被描点摊到了 ~200mm 的路段上，没有一个"瞬间 90°"。
     *
     * 取 80（实测本车过弯横向加速度 50~90 mm/s²，80 约等于用掉八成抓地）：
     *   直道(κ≈0)      -> 封顶 M_SPEED = 10
     *   R=600          -> 7.5
     *   R=400          -> 6.1
     *   R=250（环岛）  -> 4.8
     *   R=150（最紧）  -> 3.7
     * 之前取 150 太乐观：R=300 还给 7.2，日志里 SP 大部分时间是 10，
     * 弯里自然压不住、走外圈。 */
    g_params.map_alat = 80.0f;
    g_params.map_speed_min = 3.0f;  /* 87mm/s，再慢速度环就不好维持平衡 */
}
