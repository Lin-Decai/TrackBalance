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

/* 车头朝向积分（单位：度）。
 *
 * 为什么需要它：pos / d / 偏航角速度 三个量描述的都是「线在车的哪一侧」，
 * 没有任何一个知道「车头现在歪了多少度」。所以车纠偏到 00100 的那一刻，
 * 位置误差为 0，控制器就撒手了，车头还是歪的，只能继续漂到另一侧。
 *
 * 这里对偏航角速度积分，得到「为了追这条线，车头累计转了多少度」；
 * 线回到中心附近后，用这一项把累计的转角还回去 —— 就是「到 00100 反转回正」。
 * 线居中时缓慢泄漏，避免在弯道上把转角一直记住。 */
static float    s_head;

/* 当前弯道减速量（速度单位）。加深立即生效，释放按 LINE_SLOWDOWN_RELEASE 逐步放。 */
static float    s_slowdown;

/* 每 1 度朝向误差折算成多少目标速差。 */
#define LINE_HEAD_GAIN   0.15f
/* 线居中时每个控制拍的泄漏系数，0.995@10ms 约等于 2 秒时间常数。 */
#define LINE_HEAD_LEAK   0.995f
/* 朝向积分上限，防止长时间偏差把积分撑爆。 */
#define LINE_HEAD_MAX    90.0f

/* ---- 弯道减速（参考 TAOtao main.c:247、:27~29 的做法）----
 * 参考：slowdown = |e| × 15/100，基础 PWM 62，最大偏差时降到 32（52%）；
 *       加深立即生效，释放每周期只放 2/62 ≈ 3%。
 * 这里换成速度单位：|pos|=100 时减掉基础速度的 45%（剩 55%），
 * 释放每 10ms 只放 0.30 个速度单位（基础 10 的 3%）。 */
#define LINE_SLOWDOWN_MAX      0.45f
#define LINE_SLOWDOWN_RELEASE  0.30f

/* ---- 粗档增益（参考 TAOtao main.c:19~20）----
 * 参考：|e| <= 50 用细档 Kp=0.10，否则粗档 Kp=0.20（2 倍）。
 * 参考偏差量纲是每探头 100，我们是 50，所以边界折半为 25。 */
#define LINE_COARSE_POS   25.0f
#define LINE_COARSE_GAIN  2.0f

/* 最近一次有效（非全白）的五路位图。
 * 用来区分「探头间隙的假丢线」和「真的跑出视野」，见 Line_Step 第 2 节。 */
static uint8_t  s_last_valid_mask;

/* 计时器（ms） */
static uint16_t s_lost_ms;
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
     * 五路光电的 pos 是五级量化（0/±25/±50/±75/±100），d 是跳变脉冲。
     * 关键在 d_alpha 定多长的尾巴：
     *   0.35 -> 时间常数 23ms ，跳一下 30ms 就没了，车走到中心时 D 已归零
     *   0.05 -> 时间常数 195ms，能横跨一次完整的位置过渡
     * 尾巴拉长后单次峰值变小（25×0.05=1.25），所以 kd 相应加大到 2.0，
     * 使单次峰值 ≈ 2.5，而中心处的残余仍有 1~2 的量级。 */
    s_p.kd = 2.0f;
    s_p.kd_yaw = 0.06f;      /* 陀螺阻尼：车头一转就反向出力 */
    s_p.pos_alpha = 0.65f;
    /* D 项滤波。0.35 的时间常数只有 23ms（10ms/ln(1/0.65)），
     * 而 pos 是阶跃跳变，D 就是"跳一下、30ms 内衰减到 0" ——
     * 车从 -50 走到 0 要 800ms，等走到中心 D 早没了，
     * 于是中心处三项全 0，只能等下一次跳变（01000）才反转。
     * 2026-11-21 实测：POS=0 时 PD=-0.00，POS=32 时 PD=5.69。
     * 0.05 的时间常数约 195ms，能横跨一次位置过渡。 */
    s_p.d_alpha = 0.05f;
    /* 中心死区：与参考对齐。参考 TAOtao 的偏差量纲是每探头 100、死区 20，
     * 我们的量纲是每探头 50，换算是 20 × (50/100) = 10。 */
    s_p.pos_dead = 10;

    s_p.steer_max = 12.0f;   /* 目标速差限幅 counts/10ms */
    s_p.steer_ramp = 4.0f;   /* 每 10ms 速差最大变化 */

    s_p.speed_base = 10.0f;
    s_p.speed_straight = 10.0f;   /* 先用同一速度：直道自动提速会破坏稳定 */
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
    s_head = 0.0f;
    s_slowdown = 0.0f;
    s_yaw_dps = 0.0f;            /* 清掉上一轮残留的角速度，否则复位后阻尼项会跳一下 */
    s_last_valid_mask = 0U;      /* 0 = 还没有历史，全白按真丢线处理 */

    s_lost_ms = 0U;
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
    s_st.h_term = 0.0f;
    s_st.last_valid_mask = 0U;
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
        s_st.h_term = 0.0f;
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
    s_st.last_valid_mask = s_last_valid_mask;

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

    /* ---------- 5.5 车头朝向积分 ----------
     * 对偏航角速度积分 = 这次纠偏一共把车头转了多少度。
     * 线回到中心附近时缓慢泄漏，把"为了追线而攒下的转角"忘掉。 */
    s_head += s_yaw_dps * ((float)dt * 0.001f);
    if (s_head > LINE_HEAD_MAX) {
        s_head = LINE_HEAD_MAX;
    } else if (s_head < -LINE_HEAD_MAX) {
        s_head = -LINE_HEAD_MAX;
    }
    {
        float magp = (s_pos_f < 0.0f) ? -s_pos_f : s_pos_f;
        if (magp < (float)s_p.pos_dead) {
            s_head *= LINE_HEAD_LEAK;
        }
    }

    /* ---------- 6. 丢线计时：只有真丢线才累计 ----------
     * gap==1（上次见到内三路）时计时清零，不设时间上限：
     * 用户 2026-11-21 确认「内三路上下文下盲开几秒、靠冻结位置纠偏找到线」是可接受的。
     * 上下文本身是否判对，用 STATUS 里的 LV 字段核对。 */
    if (photo->lost != 0U) {
        if (gap == 0U) {
            if (s_lost_ms < 60000U) {
                s_lost_ms = (uint16_t)(s_lost_ms + dt);
            }
        } else {
            s_lost_ms = 0U;
        }
    } else {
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
        /* 粗档增益：偏差大时 Kp 翻倍（参考 main.c:19~20 的分段比例系数）。 */
        s_st.p_term = ((mag > LINE_COARSE_POS)
                       ? (s_p.kp * LINE_COARSE_GAIN)
                       : s_p.kp) * err;
        s_st.d_term = s_p.kd * s_d_f;
        s_st.y_term = s_p.kd_yaw * s_yaw_dps;
        /* 朝向项：把「为了追线攒下的转角」在回正时还回去。
         * 位置项在中心本来就是 0，这一项是唯一能在 00100 出力的，
         * 也就是用户要的「到中心就反转回正」。 */
        s_st.h_term = LINE_HEAD_GAIN * s_head;
        steer = s_st.p_term + s_st.d_term + s_st.y_term + s_st.h_term;

        /* 弯道减速：与参考一致 —— 目标减速量与 |pos| 成正比（连续，不分档），
         * 加深立即生效、释放每拍只放一小步，避免出弯时速度突然跳变。 */
        {
            float mag_c = (mag > 100.0f) ? 100.0f : mag;
            float slow_target = s_p.speed_base * LINE_SLOWDOWN_MAX * (mag_c / 100.0f);

            if (slow_target > s_slowdown) {
                s_slowdown = slow_target;          /* 进弯：立刻减到位 */
            } else {
                s_slowdown -= LINE_SLOWDOWN_RELEASE;
                if (s_slowdown < slow_target) {
                    s_slowdown = slow_target;
                }
                if (s_slowdown < 0.0f) {
                    s_slowdown = 0.0f;
                }
            }
            speed = s_p.speed_base - s_slowdown;

            /* 完全在线上且减速已放完，才用直道速度。 */
            if (mag < 1.0f && s_slowdown <= 0.0f) {
                speed = s_p.speed_straight;
            }
        }
    } else {
        /* 丢线状态不跑 PD，三份出力都记 0。 */
        s_st.err = 0.0f;
        s_st.p_term = 0.0f;
        s_st.d_term = 0.0f;
        s_st.y_term = 0.0f;
        s_st.h_term = 0.0f;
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
