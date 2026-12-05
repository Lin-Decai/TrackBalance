#ifndef PARAM_H
#define PARAM_H

#include <stdint.h>

/* 可调参数集中管理（RAM-only，掉电丢失）。
 * 字段与江协科技平衡车「06-平衡车程序优化」的 PID_t 一一对应：
 *   angle_*  -> AnglePID（Kp/Ki/Kd + 积分限幅 + 输出限幅 + 静摩擦补偿）
 *   speed_*  -> SpeedPID（输出即目标倾角）
 *   turn_*   -> TurnPID（差速闭环）
 * 增益不乘/不除 dt，数值以 control_period_ms 固定为前提。 */
typedef struct {
    /* 调度与安全 */
    uint32_t control_period_ms;
    float    motor_duty_max;     /* 输出限幅（%） */
    float    fall_angle_deg;     /* 倒地保护角度 */

    /* 角度环 */
    float angle_kp;
    float angle_ki;
    float angle_kd;
    float angle_integral_max;    /* ErrorIntMax，负值自动取反 */
    float angle_out_offset;      /* OutOffset：静摩擦补偿 */
    float angle_out_soft_zone;   /* A_SOFT：补偿渐入区，单位为补偿前 PID 占空比；0=原行为 */

    /* 速度环 */
    float speed_kp;
    float speed_ki;
    float speed_kd;
    float speed_integral_max;    /* ErrorIntMax */
    float speed_out_max;         /* OutMax：输出即目标倾角的限幅（度） */
    float pos_kp;                /* 位置环 P：按累计位移(mm)修正目标倾角，度/mm */
    float pos_kd;                /* 位置环 D：按当前速度修正，度/(counts/10ms) */

    /* 转向环（差速闭环，目标来自五路光电偏差） */
    float turn_kp;
    float turn_ki;
    float turn_kd;
    float turn_integral_max;
    float turn_out_max;          /* DifPWM 限幅 */

    /* IMU 安装轴向标定 */
    uint32_t pitch_axis;         /* 0: 俯仰取 ax；1: 取 ay */
    float    pitch_zero_deg;     /* 直立静止时的原始加速度角 */
    float    pitch_sign;         /* +1/-1：同时作用于角度和角速度 */
    float    gyro_bias_dps;      /* 俯仰轴陀螺零偏（°/s），CALGYRO 自动标定 */
    float    yaw_bias_dps;       /* 偏航轴陀螺零偏（°/s），地图循迹积分航向时必须扣掉 */

    /* 当前目标 */
    float target_speed;

    /* ---- 环岛（光电感知 Y 口后的环内模式）----
     * 环内是纯陀螺跑圆：速差 = 速度 × 轮距 / 半径；跑满 360° 再盲走一段。 */
    float    ring_speed;          /* 环内速度 counts/10ms */
    float    ring_radius_mm;      /* 环内跑圆的半径 mm，越小转得越急 */
    uint32_t ring_timeout_ms;     /* 环内超时 */
    uint32_t ring_cool_ms;        /* 出环后多久才允许再次识别环岛（ms） */
    uint32_t ring_straight_ms;    /* 跑完 360° 后继续忽略感知直行的时间（ms） */

    /* ---- 预建图循迹（map_track）---- */
    float map_cpm;               /* counts/mm：里程当量，必须先标定 */
    /* 里程缩放系数（打滑修正）：实际距离 / 推算距离，1.0 = 不修正。
     * 平衡车在死区附近持续做姿态修正，轮子空转多，推算里程会偏大。 */
    float map_oscale;
    float map_track_mm;          /* 轮距 mm，用于把角速度换成左右轮速差 */
    float map_ld_mm;             /* Pure Pursuit 前视距离 mm */
    float map_kff;               /* 地图前馈权重 0~1 */
    /* 按【路径几何曲率】限速：v_max = sqrt(a_lat / κ_path)。
     * κ 取的是路径本身的曲率，与"车偏了多少"无关 —— 直道全速，弯道自动降速。
     * 原来的减速是按控制曲率算的，车一偏就饱和，等于全程打七折。 */
    float map_alat;              /* 横向加速度预算 mm/s^2，越大过弯越快 */
    float map_speed_min;         /* 弯道最低速 counts/10ms */
    /* 地图循迹的陀螺阻尼（counts/10ms 每 °/s）。
     * 光电模式有 PY=Kd_yaw*GZ 抑制振荡，地图这路原来完全没有阻尼，
     * 纯跟踪等于一根无阻尼弹簧，实测必然左右摆。 */
    float map_kyaw;
    float map_kpos;              /* 光电横向修正增益（只改转向） */
    /* 光电横向修正的 D 增益：e 每跳变 1 个单位给多少 counts/10ms。
     * 原来是硬编码 0.06 —— 而 pos 会因为换探头一帧跳 200，等于一帧就
     * 打 12 counts，比整条差速限幅还大。现在跟 M_KPOS 一样可调，
     * 现场按 M_KPOS 的 1/3 左右起步。 */
    float map_kpos_d;
    /* 弯道限速系数：分区表判为弯道时，目标速度乘这个数。
     * 弯道里光电是关的（纯预建图），原来靠"丢线降速"顺带把速度压到
     * 0.55 倍，属于副作用；现在弯道不再累计丢线，这条把它显式做出来。
     * 0.55 × M_SPEED(6.0) = 3.3，和 2026-11-25 实测的 SP 一致。 */
    float map_cspd;
    /* 环岛相切点纠偏增益（counts/10ms 每 1 个 pos 单位）。
     * 只在两个六边形环"黑带与平滑线贴合"的那几个窗口里生效：
     *   00100 不动作；偏出的按幅度成比例补；全白往弯心补。
     * 和 M_KPOS 是两个用途 —— 那个管直道闭环，这个管弯道里的检查站。
     * 0 = 关闭。 */
    float map_cpk;
    /* 位姿修正增益：混合模式下用光电测到的横向偏差直接修正地图位姿，
     * 单位 mm / 每个 pos 单位，每 10ms 修正一点。
     * 没有这一项时，地图只靠编码器+陀螺推位姿，和光电各说各话、互相打架；
     * 加上之后地图会"跟着光电走"，两者始终一致。 */
    float map_kpose;
    float map_speed;             /* 地图模式基础速度 counts/10ms */
    /* 混合模式的航向保持增益（counts/10ms 每 1° 航向误差）。
     * 光电模式没有航向基准，只能把偏航角速度积分成 s_head 来实现
     * "到 00100 反转回正"；混合模式里地图直接给出路径切向，航向误差
     * 是绝对量，用这一项把车头扳回切线。0 = 关闭（退回纯光电）。 */
    float map_khd;
    /* 差速限幅比：目标速差最多是平均速度的多少倍。
     * 1.3 = 内轮可以短暂反转；更大 → 转弯半径更小，但内轮刮擦更狠。
     * 急弯（L04/M08/M14，路径 R≈290mm）转不过来时先动这个。 */
    float map_dif;
    /* 转向环反馈里"陀螺等效差速"占的比例，0~1。
     * 0   = 只用编码器差速（老行为，缓弯分辨不出要求的那点差速）
     * 1   = 只用陀螺（分辨率 0.1°/s，缓弯才控得住；但对打滑的补偿是"真"的）
     * 0.5 = 融合，推荐从这里试。 */
    float turn_gyro;
} AppParams;

extern AppParams g_params;

void Param_Init(void);

#endif /* PARAM_H */
