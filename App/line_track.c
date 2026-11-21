#include "line_track.h"

/* ============================================================================
 * 循迹状态机（简化版）
 *
 * 只有 NORMAL / LOST 两种状态 + 起步/停止斜坡。
 * 时间基准：now_ms 由调用者传入，模块内部只用差值。
 * ==========================================================================*/

static LineParams s_p;
static LineStatus s_st;

/* 滤波与调度 */
static uint32_t s_last_ms;
static uint32_t s_state_ms;
static float    s_pos_f;
static float    s_d_f;
static float    s_err_prev;      /* 上一拍的「死区后偏差」，D 项差分用 */
static float    s_yaw_dps;
static float    s_steer_prev;

/* 最近一次有效（非全白）的五路位图。
 * 用来区分「探头间隙的假丢线」和「真的跑出视野」，见 Line_Step 第 2 节。 */
static uint8_t  s_last_valid_mask;

/* 探头间隙的最长容忍时间。
 * 2026-11-21 实测：车在 01000 之后全白持续 2.6~2.7 秒，期间完全看不见线
 * 却仍在以全速前进 —— 那早就不再是"相邻两个探头之间"了。
 * 600ms 大约是正常过间隙时间（50~150ms）的 4~12 倍，足够保守。 */
#define LINE_GAP_MAX_MS  600U

/* 计时器（ms） */
static uint16_t s_lost_ms;
static uint16_t s_gap_ms;      /* 本次间隙已经持续多久 */
static uint16_t s_straight_ms;

/* 丢线前的最后位置，用于决定找回方向 */
static int16_t  s_pos_before_lost;

/* 起步/停止斜坡 */
static TrackRunState s_run_state;
static uint32_t s_run_ms;
static float    s_run_scale;
static float    s_stop_from;

static float clampf(float v, float lo, float hi)
{
    if (v > hi) {
        return hi;
    }
    if (v < lo) {
        return lo;
    }
    return v;
}

static uint8_t elapsed(uint32_t now, uint32_t since, uint32_t ms)
{
    return ((uint32_t)(now - since) >= ms) ? 1U : 0U;
}

static void set_state(TrackState st, uint32_t now)
{
    s_st.state = st;
    s_state_ms = now;
}

void Line_SetYawRate(float dps)
{
    s_yaw_dps = dps;
}

static void load_default_params(void)
{
    /* 循迹 PD：steer 是「目标速差 counts/10ms」，不是占空比。
     * pos=100 希望差速约 8，所以 kp 取 0.08；kd 按循环差分给 0.15。 */
    s_p.kp = 0.08f;
    /* 位置微分。
     *
     * 2026-11-21 实测结论：五路光电的 pos 是五级量化（0/±25/±50/±75/±100），
     * 所以 d 不是连续值，而是每个传感器跳变瞬间的一个脉冲：
     *   跳变 25~50 -> 经 d_alpha=0.35 滤波后 d≈8.75 -> ×kd
     * kd=1.5 时 PD≈13，是 PP 的两倍多，输出总和到 ±19，
     * 远超 0.8×speed 的限幅，整段被削掉，等于白加。
     * 所以合理范围是 0.2~0.5，不是越大越好。 */
    s_p.kd = 0.5f;
    s_p.kd_yaw = 0.06f;      /* 陀螺阻尼：车头一转就反向出力 */
    s_p.pos_alpha = 0.65f;
    s_p.d_alpha = 0.35f;
    /* 中心死区：与参考对齐。参考 TAOtao 的偏差量纲是每探头 100、死区 20，
     * 我们的量纲是每探头 50，换算是 20 × (50/100) = 10。 */
    s_p.pos_dead = 10;

    s_p.steer_max = 12.0f;   /* 目标速差限幅 counts/10ms */
    s_p.steer_ramp = 4.0f;   /* 每 10ms 速差最大变化 */

    s_p.speed_base = 8.0f;
    s_p.speed_straight = 8.0f;   /* 先用同一速度：直道自动提速会破坏稳定 */
    s_p.straight_ms = 150U;

    s_p.lost_ms = 250U;          /* 一个传感器间隙不会触发 */
    s_p.search_steer = 6.0f;     /* 找回时的目标速差，不要打死 */
    s_p.search_timeout_ms = 1500U;

    s_p.start_ramp_ms = 600U;
    s_p.stop_ramp_ms = 500U;
}

void Line_Init(void)
{
    load_default_params();
    Line_Reset();
}

void Line_Reset(void)
{
    s_last_ms = 0U;
    s_state_ms = 0U;
    s_pos_f = 0.0f;
    s_d_f = 0.0f;
    s_err_prev = 0.0f;
    s_steer_prev = 0.0f;
    s_yaw_dps = 0.0f;            /* 清掉上一轮残留的角速度，否则复位后阻尼项会跳一下 */
    s_last_valid_mask = 0U;      /* 0 = 还没有历史，全白按真丢线处理 */

    s_lost_ms = 0U;
    s_gap_ms = 0U;
    s_straight_ms = 0U;
    s_pos_before_lost = 0;

    s_run_state = TRACK_RUN_OFF;
    s_run_ms = 0U;
    s_run_scale = 0.0f;
    s_stop_from = 0.0f;

    s_st.enabled = 0U;
    s_st.run_state = TRACK_RUN_OFF;
    s_st.state = TRACK_ST_NORMAL;
    s_st.mask = 0U;
    s_st.active = 0U;
    s_st.pos_raw = 0;
    s_st.pos = 0;
    s_st.steer = 0.0f;
    s_st.speed = 0.0f;
    s_st.lost = 1U;
    s_st.err = 0.0f;
    s_st.p_term = 0.0f;
    s_st.d_term = 0.0f;
    s_st.y_term = 0.0f;
    s_st.gap = 0U;
    s_st.lost_ms = 0U;
}

void Line_SetEnabled(uint8_t enable)
{
    if (enable != 0U && s_st.enabled == 0U) {
        Line_Reset();
        s_st.enabled = 1U;
        s_st.lost = 1U;
        s_run_state = TRACK_RUN_ON;
        s_run_scale = 1.0f;
        s_st.run_state = s_run_state;
    } else if (enable == 0U) {
        s_st.enabled = 0U;
        s_st.run_state = TRACK_RUN_OFF;
        s_run_state = TRACK_RUN_OFF;
        s_run_scale = 0.0f;
        s_st.steer = 0.0f;
        s_st.speed = 0.0f;
        s_st.state = TRACK_ST_NORMAL;
    }
}

uint8_t Line_IsEnabled(void)
{
    return s_st.enabled;
}

void Line_Start(uint32_t now_ms)
{
    Line_Reset();
    s_st.enabled = 1U;
    s_st.lost = 1U;
    s_run_ms = now_ms;
    s_stop_from = 0.0f;

    if (s_p.start_ramp_ms == 0U) {
        s_run_state = TRACK_RUN_ON;
        s_run_scale = 1.0f;
    } else {
        s_run_state = TRACK_RUN_STARTING;
        s_run_scale = 0.0f;
    }
    s_st.run_state = s_run_state;
}

void Line_Stop(uint32_t now_ms)
{
    if (s_st.enabled == 0U) {
        return;
    }
    if (s_run_state == TRACK_RUN_STOPPING) {
        return;
    }

    s_stop_from = s_run_scale;
    s_run_ms = now_ms;

    if (s_p.stop_ramp_ms == 0U || s_stop_from <= 0.0f) {
        s_run_scale = 0.0f;
        s_run_state = TRACK_RUN_OFF;
        s_st.enabled = 0U;
    } else {
        s_run_state = TRACK_RUN_STOPPING;
    }
    s_st.run_state = s_run_state;
}

uint8_t Line_IsRunning(void)
{
    return (s_run_state != TRACK_RUN_OFF) ? 1U : 0U;
}

TrackRunState Line_GetRunState(void)
{
    return s_run_state;
}

void Line_Step(const PhotoState *photo, uint32_t now_ms)
{
    if (photo == 0) {
        return;
    }

    s_st.mask = photo->mask;
    s_st.active = photo->active;
    s_st.pos_raw = photo->pos;
    s_st.lost = photo->lost;

    if (s_st.enabled == 0U) {
        s_st.steer = 0.0f;
        s_st.speed = 0.0f;
        s_st.state = TRACK_ST_NORMAL;
        s_st.err = 0.0f;
        s_st.p_term = 0.0f;
        s_st.d_term = 0.0f;
        s_st.y_term = 0.0f;
        s_st.gap = 0U;
        s_st.lost_ms = 0U;
        return;
    }

    uint32_t dt = 10U;
    if (s_last_ms != 0U) {
        uint32_t d = now_ms - s_last_ms;
        dt = (d < 1U) ? 1U : ((d > 50U) ? 50U : d);
    }
    s_last_ms = now_ms;

    /* ---------- 0. 起步/停止斜坡 ---------- */
    if (s_run_state == TRACK_RUN_STARTING) {
        if (s_p.start_ramp_ms == 0U) {
            s_run_scale = 1.0f;
            s_run_state = TRACK_RUN_ON;
        } else {
            float t = (float)(now_ms - s_run_ms) / (float)s_p.start_ramp_ms;
            s_run_scale = clampf(t, 0.0f, 1.0f);
            if (t >= 1.0f) {
                s_run_state = TRACK_RUN_ON;
            }
        }
    } else if (s_run_state == TRACK_RUN_STOPPING) {
        if (s_p.stop_ramp_ms == 0U) {
            s_run_scale = 0.0f;
            s_run_state = TRACK_RUN_OFF;
            s_st.enabled = 0U;
        } else {
            float t = (float)(now_ms - s_run_ms) / (float)s_p.stop_ramp_ms;
            if (t >= 1.0f) {
                s_run_scale = 0.0f;
                s_run_state = TRACK_RUN_OFF;
                s_st.enabled = 0U;
            } else {
                s_run_scale = s_stop_from * (1.0f - t);
            }
        }
    } else if (s_run_state == TRACK_RUN_ON) {
        s_run_scale = 1.0f;
    } else {
        s_run_scale = 0.0f;
    }
    s_st.run_state = s_run_state;

    /* ---------- 1. 记录最近一次有效位图 ---------- */
    if (photo->lost == 0U) {
        s_last_valid_mask = photo->mask;
    }

    /* ---------- 2. 区分「间隙假丢线」和「真丢线」 ----------
     *
     * 五路探头之间有空隙，黑线走在两个探头正中间时哪一路都不亮，
     * 表现为 active==0。这时候 line_track 收到的是 pos=0（"居中"的假象），
     * 所以位置要保持上一次值，不能归零。
     *
     * 更关键的是判定：如果上一次看到的是内三路之一（bit1/2/3），
     * 那 00000 只可能是「相邻两个探头之间」，车不会瞬移，
     * 这种情况无论持续多久都不能判成丢线。
     * 只有上一次看到的是最外侧（bit0 或 bit4）时，全白才可能是真的跑出视野。 */
    uint8_t gap = 0U;
    if (photo->lost != 0U && (s_last_valid_mask & 0x0EU) != 0U) {
        gap = 1U;
    }

    /* ---------- 3. 位置滤波（丢线期间保持上一次位置） ---------- */
    float pos_in = (float)photo->pos;
    if (photo->lost != 0U) {
        pos_in = s_pos_f;
    }
    s_pos_f += s_p.pos_alpha * (pos_in - s_pos_f);

    /* ---------- 4. 中心死区：置零「偏差」本身 ----------
     * 与参考 TAOtao main.c 一致：
     *   if ((line_error >= -DEAD) && (line_error <= DEAD)) { line_error = 0; }
     * 死区作用在偏差上，后面的 P 和 D 都使用死区后的偏差。 */
    float err = s_pos_f;
    if (err >= -(float)s_p.pos_dead && err <= (float)s_p.pos_dead) {
        err = 0.0f;
    }

    /* ---------- 5. 偏差差分（D 项用死区后的偏差，按循环差分不除总时间） ------ */
    float d_raw = (err - s_err_prev) * (10.0f / (float)dt);
    s_d_f += s_p.d_alpha * (d_raw - s_d_f);
    s_err_prev = err;

    /* ---------- 6. 丢线计时 ---------- */
    if (photo->lost != 0U) {
        if (gap != 0U) {
            /* 探头间隙：先不判丢线，但间隙本身也要计时。
             * 超过 LINE_GAP_MAX_MS 说明车其实已经跑出去了，升级成真丢线。 */
            if (s_gap_ms < 60000U) {
                s_gap_ms = (uint16_t)(s_gap_ms + dt);
            }
            if (s_gap_ms < LINE_GAP_MAX_MS) {
                s_lost_ms = 0U;
            } else {
                gap = 0U;      /* 不再当作间隙，下面按真丢线累计 */
            }
        }
        if (gap == 0U) {
            if (s_lost_ms < 60000U) {
                s_lost_ms = (uint16_t)(s_lost_ms + dt);
            }
        }
    } else {
        s_gap_ms = 0U;
        s_lost_ms = 0U;
    }

    uint8_t center = (uint8_t)((photo->mask & 0x04U) >> 2);
    int16_t mag_raw = (photo->pos < 0) ? (int16_t)(-photo->pos) : photo->pos;
    uint8_t straight = (photo->active <= 2U && center != 0U && mag_raw <= 20)
                     ? 1U : 0U;
    if (straight != 0U) {
        if (s_straight_ms < 60000U) {
            s_straight_ms = (uint16_t)(s_straight_ms + dt);
        }
    } else {
        s_straight_ms = 0U;
    }

    /* ---------- 7. 状态迁移 ---------- */
    if (s_st.state == TRACK_ST_NORMAL) {
        if (s_lost_ms >= s_p.lost_ms) {
            s_pos_before_lost = (int16_t)s_pos_f;
            set_state(TRACK_ST_LOST, now_ms);
        }
    } else {
        if (photo->lost == 0U) {
            set_state(TRACK_ST_NORMAL, now_ms);
        }
    }

    /* ---------- 8. 输出 ---------- */
    float steer = 0.0f;
    float speed = s_p.speed_base;

    if (s_st.state == TRACK_ST_NORMAL) {
        float mag = (err < 0.0f) ? -err : err;

        /* 与参考对齐：P 和 D 都用「死区后的偏差」（见第 4/5 步）。
         *
         * 陀螺项不在这份参考里 —— TAOtao 的车上没有陀螺，它的转向量只有
         * 比例项 + 偏差差分。陀螺项来自平衡车转向环参考
         * 「PWM = Kp×偏差 + Kd×陀螺仪 Z 轴角速度」，是为平衡车加的。
         * 不想要它就把 L_KDYAW 设成 0，剩下的结构就和参考一致了。 */
        s_st.err = err;
        s_st.p_term = s_p.kp * err;
        s_st.d_term = s_p.kd * s_d_f;
        s_st.y_term = s_p.kd_yaw * s_yaw_dps;
        steer = s_st.p_term + s_st.d_term + s_st.y_term;

        /* 弯道减速：偏差越大越慢，给纠偏争取时间 */
        if (mag >= 60.0f) {
            speed = s_p.speed_base * 0.70f;
        } else if (mag >= 30.0f) {
            speed = s_p.speed_base * 0.85f;
        } else if (s_straight_ms >= s_p.straight_ms) {
            speed = s_p.speed_straight;
        } else {
            speed = s_p.speed_base;
        }
    } else {
        /* 丢线状态不跑 PD，三份出力都记 0。 */
        s_st.err = 0.0f;
        s_st.p_term = 0.0f;
        s_st.d_term = 0.0f;
        s_st.y_term = 0.0f;
        /* 丢线：沿最后一次偏移方向搜索；超时就不转，只保持平衡 */
        int8_t dir = (s_pos_before_lost > 10)
                   ? 1
                   : ((s_pos_before_lost < -10) ? -1 : 1);
        if (elapsed(now_ms, s_state_ms, s_p.search_timeout_ms) != 0U) {
            steer = 0.0f;
        } else {
            steer = (float)dir * s_p.search_steer;
        }
        speed = s_p.speed_base * 0.40f;   /* 慢速爬行，比原地打转更容易找回 */
    }

    /* ---------- 6. 斜坡缩放 + 限幅 + 斜率限制 ---------- */
    speed *= s_run_scale;
    steer *= s_run_scale;

    /* 关键：差速必须小于目标速度，保证两个轮子都还在前进方向。
     * 加法叠加时如果不约束，「ave - dif/2」会把一个轮子推成反转，
     * 实测表现就是「一轮后转、另一轮不动，车原地拧」。
     *
     * 比值决定内轮还能剩多少速度：内轮 = ave×(1 − 比值/2)。
     *   0.8 -> 内轮 0.6×ave（原值，太保守）
     *   1.4 -> 内轮 0.3×ave（仍然正转，安全）
     *   2.0 -> 内轮 0，是理论极限
     *
     * 2026-11-21 实测：赛道边缘 |pos|=100 时 PP 已经到 ±8，
     * 而 0.8×speed 只给 4.5，44% 的转向力被扔掉，
     * 而整次采集有 77% 的时间待在 |pos|=100。所以放到 1.4。 */
    if (speed > 0.0f) {
        float lim = speed * 1.4f;
        steer = clampf(steer, -lim, lim);
    }

    steer = clampf(steer, -s_p.steer_max, s_p.steer_max);
    float step = s_p.steer_ramp * ((float)dt / 10.0f);
    if (step > 0.0f) {
        steer = clampf(steer, s_steer_prev - step, s_steer_prev + step);
    }
    s_steer_prev = steer;

    if (s_st.enabled == 0U) {
        steer = 0.0f;
        speed = 0.0f;
    }

    s_st.pos = (int16_t)s_pos_f;
    s_st.steer = steer;
    s_st.speed = speed;
    s_st.gap = gap;
    s_st.lost_ms = s_lost_ms;
}

const LineStatus *Line_Get(void)
{
    return &s_st;
}

LineParams *Line_GetParams(void)
{
    return &s_p;
}
