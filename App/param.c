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
    g_params.angle_kp = 3.0f;
    g_params.angle_ki = 0.0f;
    g_params.angle_kd = 9.0f;
    g_params.angle_integral_max = 600.0f;   /* ErrorIntMax，Ki=0 时不起作用 */
    g_params.angle_out_offset = 43.0f;      /* 静摩擦补偿 */
    g_params.angle_out_soft_zone = 0.0f;    /* 保留实车基线，蓝牙 A_SOFT 可开启渐入 */

    g_params.speed_kp = 0.6f;
    g_params.speed_ki = 0.015f;
    g_params.speed_kd = 0.0f;
    g_params.speed_integral_max = 100.0f;   /* ErrorIntMax */
    g_params.speed_out_max = 20.0f;         /* 目标倾角限幅（度） */

    /* 转向环：初始关闭，之后在线整定。 */
    /* 2026-11-20：循迹差速改由 TurnPID 闭环执行，转向环必须使能。 */
    g_params.turn_kp = 2.5f;
    g_params.turn_ki = 0.3f;
    g_params.turn_kd = 0.0f;
    g_params.turn_integral_max = 20.0f;
    g_params.turn_out_max = 50.0f;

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
    g_params.test_speed = 10.0f;

    /* ---- 预建图循迹 ----
     * map_cpm 必须实测：手推车走 1000mm，读编码器累计计数，
     * cpm = 计数 / 1000。它同时出现在位姿积分和转向换算两处。 */
    /* 2026-11-22 实测标定：手推 1470mm，剔掉一次明显推短的 4905 后
     * 取 5084/5024/4964/5014/5014/4974，平均 5012.3 -> 3.410 counts/mm
     * （标准差 0.78%，3 米赛道累积误差约 ±23mm）。中位数法得 3.411，一致。 */
    /* 环岛：六边形边长 273~376mm（取自预建图），按 3.41 counts/mm 取 1100 */
    /* 环内纯陀螺开环。半径由 速差 = v·W/R 随速度自动缩放，改速度不改轨迹。 */
    g_params.ring_speed = 8.0f;
    g_params.ring_hd_k = 0.35f;
    g_params.ring_pos_k = 0.05f;
    g_params.ring_turn_deg = 60.0f;
    g_params.ring_side_cnt = 1100.0f;
    g_params.ring_pos_trig = 40.0f;
    g_params.ring_speed_k = 0.60f;
    g_params.ring_turn_out = 40.0f;   /* 当前未使用，保留键位 */
    /* 环内跑圆半径【设定值】mm。这是控制量，不是几何尺寸：
     *   速差 = 速度 × 轮距 / R  ->  R 越小，转向越急、实际圆越小。
     * 速度不影响圆的大小（走多远和转多少同时变，约掉了），只影响一圈的时间。
     *
     * 2026-11-22 实车二分法结果（速度 8）：
     *   150 太小、300 偏外、240 刚好  <- 最终取值
     * 曾把 400 当成"更紧"（方向理解反了），车直接跑到环岛外面。 */
    g_params.ring_radius_mm = 240.0f;
    g_params.ring_hold = 400U;
    g_params.ring_cool = 800U;
    /* R=300mm 时一圈约 1.88m，速度 6 计数/10ms(176mm/s) 需要约 10.7s，
     * 留一倍余量防止死区导致跑不完 */
    g_params.ring_timeout_ms = 20000U;
    /* 出环后 30 秒内不再识别环岛：否则跑完一圈回到同一个 Y 口会立刻再进 */
    g_params.ring_cool_ms = 30000U;
    /* 跑完 360° 后先盲走直行 3 秒，把车带离 Y 口再恢复感知 */
    g_params.ring_straight_ms = 3000U;
    /* 保留字段但已不使用：删掉会让 AppParams 变短、Flash 里的参数记录失效，
     * 用户刚调好的整定值会被清掉。功能已撤销（检测到 Y 口立刻起转）。 */
    g_params.ring_delay_ms = 0U;

    /* ---- 预建图循迹（map_track）---- */
    g_params.map_cpm = 3.410f;
    g_params.map_oscale = 1.0f;   /* 打滑修正：推算里程偏大时调到 <1 */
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
    g_params.map_speed = 8.0f;
}
