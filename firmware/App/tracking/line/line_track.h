#ifndef LINE_TRACK_H
#define LINE_TRACK_H

#include <stdint.h>
#include "photoelectric.h"

/* ============================================================================
 * 循迹决策层：五路光电 -> 目标速度 + 目标速差
 *
 * 2026-11-20 重构。参考：
 *   TAOtao-66-hub/stm32-pd-line-follower
 *     五路加权平均偏差 + 中心死区 + 偏差差分 PD + 弯道减速
 *     短时丢线保留输出、沿最后方向搜索、超时停
 *   掘金《让小车沿线转得顺：循迹位置环 PID》
 *     循迹环只输出「左右轮目标速度」，由内层速度环去追
 *
 * 本模块处理直道、弯道、丢线搜索和环岛入口。
 *
 * 约定（与 photoelectric.h / balance.h 一致）：
 *   pos   : -100 最左 .. +100 最右，0 = 居中
 *   steer : 左右轮【目标速差】counts/10ms，正 = 左快右慢 = 右转
 *   speed : 目标平均速度 counts/10ms
 * ==========================================================================*/

typedef enum {
    TRACK_ST_NORMAL = 0,   /* 正常循迹 */
    TRACK_ST_LOST          /* 丢线 */
} TrackState;

typedef enum {
    TRACK_RUN_OFF = 0,     /* 未运行 */
    TRACK_RUN_STARTING,    /* 起步斜坡 */
    TRACK_RUN_ON,          /* 正常循迹 */
    TRACK_RUN_STOPPING     /* 停止斜坡，结束后自动 OFF */
} TrackRunState;

typedef enum {
    LINE_E_NORMAL, LINE_E_CORNER, LINE_E_RING, LINE_E_CROSS,
    LINE_E_SEARCH, LINE_E_BRAKE, LINE_E_BACK, LINE_E_TURN, LINE_E_HOLD,
    LINE_E_OFFSET, LINE_E_BACK_STRAIGHT
} LineElementState;

/* 两类弯道各自保存制动、回退和重入参数。速度为 counts/10ms，时间为 ms。 */
typedef struct {
    float stop;
    float back_speed;
    float back_creep;
    float heading_kp;
    float heading_max;
    float turn_speed;
    float inner;
    float turn_duty;          /* 重入时的差速 PWM 上限，% */
    float pivot_kp;
    float pivot_dead;
    float pivot_extra;
    float steer_max;
    float steer_ramp;
    float ramp;
    uint16_t brake_ms;
    uint16_t back_slow_counts;
    uint16_t back_ms;
    uint16_t back_counts;
    uint16_t back_brake_ms;
    uint16_t turn_ms;
    uint16_t hold_ms;
} LineCornerParams;

typedef struct {
    /* ---- 循迹 PD ---- */
    float    kp;            /* 位置 -> 目标速差 */
    float    kd;            /* 偏差变化量 -> 目标速差（按循环差分，按 dt 归一） */
    float    kd_yaw;        /* 陀螺 Z 轴角速度 -> 目标速差 */
    float    pos_alpha;     /* 位置一阶低通 0~1，越大越跟手 */
    float    d_alpha;       /* 微分一阶低通 0~1 */
    int16_t  pos_dead;      /* 中心死区：|pos| 小于它时不纠偏 */

    /* ---- 输出 ---- */
    float    steer_max;     /* 目标速差限幅 */
    float    steer_ramp;    /* 每 10ms 速差最大变化量 */

    /* ---- 速度 ---- */
    float    speed_base;      /* 普通速度 */
    float    speed_straight;  /* 完全居中时用的直道速度 */

    /* ---- 丢线 ---- */
    uint16_t lost_ms;          /* 连续无线的判定时间 */
    float    search_steer;     /* 找回时的目标速差 */
    uint16_t search_timeout_ms;/* 找回超时就停转 */
    /* 丢线掉头与急弯误触发的三个阈值（原来是编译期常数，改一次要重烧） */
    float    flip_sharp_deg;   /* 急弯：转过这么多度掉头 */
    float    flip_gentle_deg;  /* 缓弯：转过这么多度掉头 */
    uint16_t sharp_cancel_ms;  /* 急弯判据后多久内出现宽掩码算误触发 */

    /* ---- 起步/停止斜坡 ---- */
    uint16_t start_ramp_ms;
    uint16_t stop_ramp_ms;

    uint16_t element_table;  /* 0 = baseline, 1 = contextual table */
    uint16_t element_ms;
    uint16_t element_counts;
    uint16_t element_fast_ms;
    uint16_t element_corner_lock_ms;
    float element_speed;
    float element_angle;
    uint16_t element_search_ms;
    float element_cross;
    uint16_t element_back_forward_max;
    uint16_t element_back_margin;
    float element_turn90;
    uint16_t element_turn90_min;
    float element_turn120;
    uint16_t element_ring_deg;
    float element_ring_entry;
    float element_ring_speed;
    LineCornerParams corner90;
    LineCornerParams corner120;
    uint16_t element_offset_ms;
    uint16_t element_offset_counts;
    uint16_t element_cross_ms;
    uint16_t element_cross_counts;
    uint16_t element_cross_hold_ms;
    float element_cross_speed;
    float element_cross_straight;
    float element_search_speed;
    float element_search_steer;
    float element_lost_speed;
    uint16_t element_ring_ms;
    uint16_t element_ring_counts;
    uint16_t element_ring_hold_ms;
    float element_ring_slow;
    float element_ring_exit_speed;
    float element_ring_steer_max;
    float element_ring_steer_ramp;
    uint16_t element_offset_hold_ms;
    float element_cross_ramp;
    float element_cross_steer_ramp;
    float element_ring_ramp;
    float element_search_turn_duty; /* 初次丢线找线的差速 PWM 上限，% */
    float corner120_back_angle;    /* 倒车转过的偏航角，° */
    float corner120_back_inner;    /* 内轮倒车速度幅值，counts/10ms */
    float corner120_back_duty;     /* 转向倒车的差速 PWM 上限，% */
    float corner120_straight_back_speed;   /* 直退速度幅值，counts/10ms */
    uint16_t corner120_straight_back_counts; /* 从开始直退起的净后退计数 */
    uint16_t corner120_straight_back_ms;    /* 直退时限，ms */
    float corner120_forward_speed;        /* 正式前转的平均前进速度，counts/10ms */
    float corner120_forward_steer;        /* 正式前转的目标速差幅值，counts/10ms */
    float corner120_center_min_angle;    /* 允许居中位图结束正式前转的偏航角，° */
} LineParams;

typedef struct {
    uint8_t       enabled;
    TrackRunState run_state;
    TrackState    state;
    uint8_t       mask;       /* 黑线位图 */
    uint8_t       active;     /* 压线路数，0 = 丢线 */
    int16_t       pos_raw;    /* 光电层原始位置 */
    int16_t       pos;        /* 滤波后位置 */
    float         steer;      /* 目标速差输出（已限幅、已斜坡） */
    float         speed;      /* 目标速度输出 */

    /* ---- 诊断用（给蓝牙 STATUS 输出，便于 PC 端拆解 steer 的来历）---- */
    float         err;        /* 死区处理后的偏差 */
    float         p_term;     /* kp * err */
    float         d_term;     /* kd * d_f */
    float         y_term;     /* kd_yaw * 偏航角速度 */
    float         h_term;     /* K_HEAD * 车头朝向积分（度） */
    float         head_deg;   /* 车头朝向积分本身（度），供遥测核对 */
    uint16_t      recover_ms; /* 「朝向优先」窗口剩余时间 */
    uint16_t      off_ms;     /* 连续处于 |pos|>=75 的时间，>400 启用过弯加码 */
    uint8_t       ring;       /* 1 = 正在环岛里（跑圆或出环盲走） */
    LineElementState element;
    uint8_t element_first;
    uint8_t element_seen;
    float turn_duty;          /* 本拍交给转向环的差速 PWM 上限，% */
    uint8_t reset_speed;
    uint8_t       gap;        /* 1 = 短暂无线且最近一次有效位图命中过内三路 */
    uint8_t       last_valid_mask; /* 最近一次有效位图，丢线判定的依据 */
    uint16_t      lost_ms;    /* 当前累计丢线时间 */
} LineStatus;

void Line_Init(void);

/* 立即关闭（保护停机用）：不做斜坡。 */
void Line_Disable(void);
uint8_t Line_IsEnabled(void);

/* 蓝牙 START / STOP：带速度斜坡，STOP 结束后自动 enabled=0，
 * 平衡环保持运行，所以车会原地直立。 */
void Line_Start(uint32_t now_ms);
void Line_Stop(uint32_t now_ms);
uint8_t Line_IsRunning(void);
TrackRunState Line_GetRunState(void);

/* 每个控制周期把 IMU 偏航角速度（°/s）送进来。 */
void Line_SetYawRate(float dps);
void Line_SetChassis(int16_t left, int16_t right);

void Line_Step(const PhotoState *photo, uint32_t now_ms);

const LineStatus *Line_Get(void);
LineParams *Line_GetParams(void);

#endif /* LINE_TRACK_H */
