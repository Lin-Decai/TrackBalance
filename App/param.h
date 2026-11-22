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

    /* 测试触发 */
    float test_speed;            /* 测试速度（counts/10ms） */

    /* ---- 环岛（光电感知 Y 口后的环内模式）----
     * 原来全是 line_track.c 里的 #define，调一次要重烧一次。 */
    float    ring_speed;          /* 环内速度 counts/10ms */
    float    ring_hd_k;           /* 航向误差(度) -> 目标速差 */
    float    ring_pos_k;          /* 横向偏差 pos -> 目标速差 */
    float    ring_turn_deg;       /* 每段转角（六边形 60°） */
    float    ring_side_cnt;       /* 每段里程（编码器计数，320mm≈1100） */
    float    ring_pos_trig;       /* |pos| 超过它也算到角了 */
    float    ring_speed_k;        /* 进场速度系数 */
    float    ring_turn_out;       /* 进场强转的差速量（当前未使用，保留键位） */
    float    ring_radius_mm;      /* 环内纯陀螺跑圆的半径 mm（六边形内切圆约 280） */
    uint32_t ring_hold;           /* 进场强制转向的里程（计数） */
    uint32_t ring_cool;           /* 退出后冷却里程（计数） */
    uint32_t ring_timeout_ms;     /* 环内超时 */
    uint32_t ring_cool_ms;        /* 出环后多久才允许再次识别环岛（ms） */
    uint32_t ring_straight_ms;    /* 跑完 360° 后继续忽略感知直行的时间（ms） */
    uint32_t ring_delay_ms;       /* 识别到 Y 口后先直行多久再开始跑圆（ms） */

    /* ---- 预建图循迹（map_track）---- */
    float map_cpm;               /* counts/mm：里程当量，必须先标定 */
    /* 里程缩放系数（打滑修正）：实际距离 / 推算距离，1.0 = 不修正。
     * 平衡车在死区附近持续做姿态修正，轮子空转多，推算里程会偏大。 */
    float map_oscale;
    float map_track_mm;          /* 轮距 mm，用于把角速度换成左右轮速差 */
    float map_ld_mm;             /* Pure Pursuit 前视距离 mm */
    float map_kff;               /* 地图前馈权重 0~1 */
    /* 地图循迹的陀螺阻尼（counts/10ms 每 °/s）。
     * 光电模式有 PY=Kd_yaw*GZ 抑制振荡，地图这路原来完全没有阻尼，
     * 纯跟踪等于一根无阻尼弹簧，实测必然左右摆。 */
    float map_kyaw;
    float map_kpos;              /* 光电横向修正增益 */
    float map_speed;             /* 地图模式基础速度 counts/10ms */
} AppParams;

extern AppParams g_params;

void Param_Init(void);

#endif /* PARAM_H */
