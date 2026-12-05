#include "param.h"

AppParams g_params;

void Param_Init(void)
{
    /* 角度环 100Hz（与江协参考一致：TIM 10ms 触发一次）。 */
    g_params.control_period_ms = 10U;

    /* 必须 <= app_config.h 的 MOTOR_DUTY_MAX，否则 Motor_Set 会被更小的宏再钳一次。 */
    g_params.motor_duty_max = 100.0f;
    /* 倒地保护阈值，单位为度。 */
    g_params.fall_angle_deg = 64.0f;

    /* 角度环默认增益与积分限幅。 */
    g_params.angle_kp = 3.0f;
    g_params.angle_ki = 0.0f;
    g_params.angle_kd = 9.0f;
    g_params.angle_integral_max = 600.0f;   /* ErrorIntMax，Ki=0 时不起作用 */
    /* 静摩擦补偿与角度环增益应一起整定。渐入区减小零输出附近的突变。 */
    g_params.angle_out_offset = 47.0f;      /* 静摩擦补偿 */
    g_params.angle_out_soft_zone = 20.0f;   /* 补偿渐入区，抑制平衡点附近的方波 */

    g_params.speed_kp = 0.6f;
    g_params.speed_ki = 0.015f;
    g_params.speed_kd = 0.0f;
    g_params.speed_integral_max = 100.0f;   /* ErrorIntMax */
    g_params.speed_out_max = 8.0f;           /* 目标倾角限幅（度） */
    /* 位置反馈用累计位移抑制零速漂移。 */
    g_params.pos_kp = 0.0f;   /* 位置比例反馈默认关闭。 */
    g_params.pos_kd = 0.100f;

    /* 转向环通过轮速差反馈执行循迹请求。 */

    g_params.turn_kp = 2.5f;
    g_params.turn_ki = 0.3f;
    g_params.turn_kd = 0.0f;
    g_params.turn_integral_max = 20.0f;
    /* 转向环输出限幅，单位为 PWM 百分点。过大的差动会增加打滑风险。 */

    g_params.turn_out_max = 16.0f;

    /* 轴向默认按「X 为车头前后轴、Z 向上」：俯仰取 ax。 */
    g_params.pitch_axis = 0U;

    /* 俯仰机械零点，单位为度。 */
    g_params.pitch_zero_deg = 0.6f;
    g_params.pitch_sign = 1.0f;
    /* 俯仰与偏航陀螺零偏，单位为度每秒。可用 CALGYRO 重新标定。 */
    g_params.gyro_bias_dps = -0.55f;
    g_params.yaw_bias_dps = 0.09f;

    g_params.target_speed = 0.0f;

    /* 环内纯陀螺开环。半径由 速差 = v·W/R 随速度自动缩放，改速度不改轨迹。 */
    g_params.ring_speed = 6.0f;
    /* 环岛圆弧半径设定值，单位为 mm。目标轮速差与半径成反比。 */
    g_params.ring_radius_mm = 240.0f;
    /* 环岛控制超时，单位为 ms。 */
    g_params.ring_timeout_ms = 20000U;
    /* 出环后 30 秒内不再识别环岛：否则跑完一圈回到同一个 Y 口会立刻再进 */
    g_params.ring_cool_ms = 30000U;
    /* 跑完 360° 后先盲走直行 3 秒，把车带离 Y 口再恢复感知 */
    g_params.ring_straight_ms = 3000U;

    /* ---- 预建图循迹（map_track）---- */
    g_params.map_cpm = 3.410f;
    /* 里程缩放系数，用于补偿轮滑引起的距离高估。 */
    g_params.map_oscale = 0.47f;
    /* 左右轮接地点中心距，单位为 mm。 */
    g_params.map_track_mm = 195.0f;
    /* Pure Pursuit 前视距离上限，单位为 mm。 */
    g_params.map_ld_mm = 150.0f;
    /* 地图转向增益。1.0 保留几何控制器的原始请求。 */
    g_params.map_kff = 1.0f;
    /* 地图模式的偏航阻尼（对应光电的 L_KDYAW）。0 = 关闭。 */
    g_params.map_kyaw = 0.06f;
    /* 光电横向比例增益。过高时可能压过地图转向。 */
    g_params.map_kpos = 0.10f;
    /* 光电横向微分增益，用于抑制连续摆动。 */
    g_params.map_kpos_d = 0.02f;

    /* 光电横向观测对地图位姿的融合增益。 */
    g_params.map_kpose = 0.25f;
    /* 地图基础速度，单位为编码器计数 / 10 ms。 */
    g_params.map_speed = 6.0f;

    /* 按路径曲率限速，v_max = sqrt(a / |kappa|)。横向加速度预算单位为 mm/s²。 */
    g_params.map_alat = 80.0f;
    g_params.map_speed_min = 4.0f;  /* 曲率限速阶段的速度下限，单位为编码器计数 / 10 ms。 */

    /* 混合模式航向保持增益。 */
    g_params.map_khd = 0.35f;

    /* 目标轮速差上限相对于参考速度的比例。 */
    g_params.map_dif = 2.5f;

    /* 对地图标记为弯道的路段应用此速度比例。 */
    g_params.map_cspd = 0.75f;

    /* 环岛相切点及辅助区的光电纠偏增益。 */
    g_params.map_cpk = 0.05f;

    /* 转向环的陀螺反馈权重。0 使用编码器反馈。 */
    g_params.turn_gyro = 0.0f;
}
