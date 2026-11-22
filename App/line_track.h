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

/* 可调参数。速度/速差单位均为 counts/10ms；时间单位 ms。 */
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
    float    speed_straight;  /* 直道速度 */
    uint16_t straight_ms;     /* 判定"直道"的持续时间 */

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
    uint8_t       ring;       /* 0=正常 1=进场强转 2=冷却 3=环内模式 */
    uint8_t       ring_k;     /* 环内已走过的段数 0..6 */
    uint8_t       gap;        /* 1 = 当前处于探头间隙（未计入丢线） */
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

void Line_Step(const PhotoState *photo, uint32_t now_ms);

const LineStatus *Line_Get(void);
LineParams *Line_GetParams(void);

#endif /* LINE_TRACK_H */
