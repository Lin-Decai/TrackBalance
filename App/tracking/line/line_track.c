#include "line_track.h"
#include "param.h"    /* 环岛参数已改为运行时可调（g_params.ring_*） */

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

/* 连续处于大偏差（|pos| >= 75）的时间，用来识别「正在过弯」。 */
static uint16_t s_off_ms;

/* 刚找回线后的剩余「朝向优先」时间（ms）。 */
static uint16_t s_recover_ms;

/* 本次丢线搜索是否已经"掉头"（一次性锁存，找到线后复位）。 */
static uint8_t  s_search_flip;

/* 丢线时最后一次有效位图是否为三路连压（0x07/0x1C），用来选掉头阈值。 */
static uint8_t  s_corner_sharp;

/* 上一次掉头时的车头朝向积分，用来判"掉头后又转了多少度"。 */
static float    s_flip_head;

/* 最近一次出现直角弯形状（0x07/0x1C）的时刻，用于时序防误触发。 */

/* 下一次丢线搜索的"起始方向提示"：0 = 按丢线前偏差决定，±1 = 强制往这边找。
 * s_search_flip 只在单次 LOST 过程中有效（进 LOST 和恢复时都会清零），
 * 所以要"跨事件"记住"刚才扫过头了、下次往反方向找"，必须单独一个变量。 */
static int8_t   s_search_hint;
static int8_t   s_search_dir_used;   /* 本次搜索实际用的方向，用来推下一次的 hint */

/* 环岛：分支方向（-1 左，+1 右）与出环冷却。 */
static uint32_t s_ring_exit_ms;   /* 最近一次退出环岛的时刻 */
static uint8_t  s_ring_exit_ok;   /* 1 = s_ring_exit_ms 有效 */
static int8_t   s_ring_side;

/* 环岛内：独立的航向积分（要累积到 360°，不能用 ±180 限幅的 s_head）。 */
static uint8_t  s_ring_mode;      /* 1 = 跑圆，2 = 出环盲走 */
static int16_t s_wheel_l, s_wheel_r;
static float s_distance, s_heading;
static float s_entry_distance, s_entry_heading;
static uint32_t s_sharp_ms;
static float s_sharp_head;
static float s_stable_distance, s_stable_heading;
static float s_stage_distance, s_stage_heading;
static float s_stop_speed, s_stop_steer;
static uint32_t s_element_ms;
static uint16_t s_center_ms;
static uint16_t s_stopped_ms;
static int8_t s_element_side;
static uint8_t s_corner90;
static uint8_t s_previous_mask;
static uint8_t s_have_stable;
static LineElementState s_brake_next;
static uint8_t s_turn_entry_mask;
static uint8_t s_fast_corner;
static uint8_t s_outer_after_corner_pair;
static uint8_t s_ring_wide;
static uint8_t s_corner_locked;
static uint32_t s_corner_clear_since;
static uint16_t s_corner_clear_ms;
static float    s_ring_hd;
static uint32_t s_ring_ms;        /* 本次进环 / 开始盲走的时刻 */

/* 每 1 度朝向误差折算成多少目标速差。 */
#define LINE_HEAD_GAIN   0.15f
/* 线居中时每个控制拍的泄漏系数，0.995@10ms 约等于 2 秒时间常数。 */
#define LINE_HEAD_LEAK   0.995f
/* 朝向积分上限。原来 90° 会在直角弯里提前饱和，
 * "转过 135° 就掉头"永远触发不了；放开到 180°。 */
#define LINE_HEAD_MAX    180.0f

/* ================= 环岛（Y 字入口） =================
 * 环岛入口的位图特征是"两段线、中间有洞"（例如 0x05 = 最左 + 中心、
 * 0x09 = 最左 + 右内侧）。但加权质心会把两段平均掉（0x05 算出来 pos=-50），
 * 控制器只当"线偏左一点"，力度和方向都不足以拐进去 —— 这就是之前
 * 车直接绕过环岛的原因。
 *
 * 所以环岛不复用 PD：一旦识别到"有洞"，就按
 *   速差 = 速度 × 轮距 / 半径
 * 用纯陀螺跑一个圆，跑满 360° 再盲走一段把车带离 Y 口。
 * 全部参数来自 g_params.ring_*（速度、半径、超时、冷却、盲走时长）。
 */

/* 过弯时朝向项的衰减系数（每 10ms），0.95 约等于 200ms 时间常数。 */
#define LINE_HEAD_CURVE_DECAY  0.95f

/* ---- 过弯加码（2026-11-21 实测）----
 * 判据用 s_off_ms：|pos|>40 持续超过 400ms 认定"真在弯里"，
 * 直道过这个区间只是路过，不可能持续 400ms，所以直道增益完全不变。
 *
 * 实测弯道：POS=50 时 PP=8.0 被陀螺项吃掉 1.7，净 5.7，而限幅允许 14.8
 * —— 瓶颈在 P 项本身；POS=100 时 PP=16 被 1.9×5.5=10.45 卡住 —— 瓶颈在限幅。
 * 所以两处一起加：P 项 ×2，差速比值放到 3.0（内轮可短暂反转，靠原地转把角度转够）。 */
#define LINE_CURVE_GAIN        2.0f
/* 急弯（90°）判据：三路连续压在车头同一侧。
 * 11100 = 0x07、00111 = 0x1C。这种掩码的质心只到 ±50，
 * 够不着 |pos|>=75 的过弯判据，但它比普通 ±50 急得多，
 * 实测 PP 只有 -8（120° 弯里是 -16~-32），所以单独加码。 */

/* 120° 缓弯判据：两路连压，且偏离中心 1.5 个间距 —— 11000(0x03) / 00011(0x18)。
 * 这类弯进弯前最多只能偏到 pos=±75，而"过弯加码"要求 |pos|>=75 持续 400ms，
 * 120° 弯撑不到 400ms 就丢线了，所以过弯加码从来没触发过。
 * 01100(0x06) / 00110(0x0C) 是线骑在中间两路之间，正常循迹也会出现，不能算。 */
#define LINE_MID_CURVE_GAIN    2.0f
#define LINE_SHARP_GAIN        2.0f

/* 车头歪到多少度以上就认为"位置信息不可信、先转向"。
 * 实测直角弯：搜索时 HD 从 +90 甩到 -76，找回线后 `PP=+8` 和 `PH=-8.56`
 * 正好抵消，输出 -0.3，车停在原地僵持。
 * 直道上 HD 只有 ±1~15°，不受影响。 */
#define LINE_HEAD_DOMINATE_DEG 45.0f
#define LINE_HEAD_DOMINATE_PGAIN 0.20f
#define LINE_CURVE_DIFF_RATIO  3.0f

/* 重新找回线后的「朝向优先」窗口（ms）。窗口内 P 项压到 25%，
 * 让 0.15×朝向积分 主导输出，实现「扫回线就立刻反转回正」。 */
/* 300ms 太短：重新扫到线后位置会在 +100/-100 之间甩一两次（约 1 秒），
 * 窗口过期后 PP 恢复满值，和 PH 一起继续往同方向打，甩过头就是左右震荡。
 * 900ms 覆盖完整的扫掠过程。 */
#define LINE_RECOVER_MS        900U
#define LINE_RECOVER_PGAIN     0.15f

/* 宽掩码（4 路以上同时压线）时朝向项的放大倍数。
 * 车头几乎垂直于黑带时五路全压线，加权质心算出来正好是 0，
 * 控制器误以为"居中"，PP=0 撒手，车靠惯性转过去又丢线。
 * 这时位置不可信，只能靠陀螺把车头拧正，所以把朝向项放大。 */
#define LINE_WIDE_HEAD_GAIN    3.0f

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

static float abs_float(float v)
{
    return (v < 0.0f) ? -v : v;
}

static uint8_t mask_is_sharp_corner(uint8_t mask)
{
    mask &= PHOTO_MASK_ALL;
    return ((mask == 0x07U) || (mask == 0x1CU)) ? 1U : 0U;
}

static void Line_Reset(void);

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

void Line_SetChassis(int16_t left, int16_t right)
{
    s_wheel_l = left;
    s_wheel_r = right;
}

static void load_default_params(void)
{
    /* 循迹输出是目标轮速差，单位 counts/10ms。 */
    s_p.kp = 0.06f;
    /* 位置微分。
     *
     * 五路光电的 pos 是五级量化（0/±25/±50/±75/±100），d 是跳变脉冲。
     * 关键在 d_alpha 定多长的尾巴：
     *   0.35 -> 时间常数 23ms ，跳一下 30ms 就没了，车走到中心时 D 已归零
     *   0.05 -> 时间常数 195ms，能横跨一次完整的位置过渡
     * 尾巴拉长后单次峰值变小（25×0.05=1.25），所以 kd 相应加大到 2.0，
     * 使单次峰值 ≈ 2.5，而中心处的残余仍有 1~2 的量级。 */
    s_p.kd = 2.0f;
    s_p.kd_yaw = 0.10f;      /* 陀螺阻尼：车头一转就反向出力（0.06 -> 0.10 抑制直道震荡） */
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

    /* 2026-11-21 弯道实测：粗档 + 过弯加码之后 PP 能到 24，
     * 但 steer_max=12 把它全削掉（POS=75 时 PP=24.00 却只剩 STEER=12.0）。
     * 放到 30，让差速比值系数成为真正的约束。 */
    s_p.steer_max = 30.0f;
    /* 斜坡是"每次变向"的硬速度上限：4.0 时从搜索的 +24 翻到 -21 要 112ms。
     * 弯道扫回线和 00100 反转都需要更快，放到 12（37ms）。 */
    s_p.steer_ramp = 12.0f;

    /* 直道与普通循迹同速，避免居中后回到较高速度。 */
    s_p.speed_base = 5.0f;
    s_p.speed_straight = 4.0f;

    /* 2026-11-21：间隙走 LV 内三路那条路，不累计丢线计时，
     * 所以这里的 250ms 是纯"真丢线"的确认延迟，缩到 120ms 让弯道反应更快。 */
    s_p.lost_ms = 120U;
    /* 2026-11-21 弯道实测：120° 弯需要转 60°，车在丢线时的角速度只有
     * 20~30°/s，要 2~3 秒才能转完；原来 1.5 秒就放弃转向，车只能直着冲出去。
     * 改成 4 秒，并把搜索转向量放到 12，让限幅而不是 search_steer 成为约束。 */
    s_p.search_steer = 28.0f;
    /* 丢线掉头阈值：急弯 135 度、缓弯 80 度；急弯误触发窗口 150ms。
     * 这里必须写数值字面量：上位机「下发配置」是从本文件解析 s_p.xxx = 数值，
     * 写成宏名会让解析失败。 */
    s_p.flip_sharp_deg = 135.0f;
    s_p.flip_gentle_deg = 80.0f;
    s_p.sharp_cancel_ms = 150U;
    s_p.search_timeout_ms = 8000U;

    s_p.start_ramp_ms = 600U;
    s_p.stop_ramp_ms = 500U;
    s_p.element_table = 1U;
    s_p.element_ms = 300U;
    s_p.element_counts = 180U;
    s_p.element_fast_ms = 60U;
    s_p.element_corner_lock_ms = 500U;
    s_p.element_speed = 4.5f;
    s_p.element_angle = 20.0f;
    s_p.element_search_ms = 3500U;
    s_p.element_cross = 1.0f;
    s_p.element_back_forward_max = 3U;
    s_p.element_back_margin = 18U;
    s_p.element_turn90 = 90.0f;
    s_p.element_turn90_min = 90U;
    s_p.element_turn120 = 50.0f;
    s_p.element_ring_deg = 360U;
    s_p.element_ring_entry = 45.0f;
    s_p.element_ring_speed = 4.5f;

    s_p.corner120.brake_ms = 800U;
    s_p.corner120.stop = 1.0f;
    s_p.corner120.back_speed = 11.0f;
    s_p.corner120.back_creep = 3.5f;
    s_p.corner120.back_slow_counts = 50U;
    s_p.corner120.back_ms = 6000U;
    s_p.corner120.back_counts = 420U;
    s_p.corner120.heading_kp = 0.15f;
    s_p.corner120.heading_max = 4.0f;
    s_p.corner120.back_brake_ms = 500U;
    s_p.corner120.turn_speed = 4.5f;
    s_p.corner120.inner = 2.0f;
    s_p.corner120.turn_duty = 40.0f;
    s_p.corner120.pivot_kp = 0.15f;
    s_p.corner120.pivot_dead = 2.0f;
    s_p.corner120.pivot_extra = 15.0f;
    s_p.corner120.turn_ms = 6000U;
    s_p.corner120.steer_max = 30.0f;
    s_p.corner120.steer_ramp = 12.0f;
    s_p.corner120.ramp = 1.0f;
    s_p.corner120.hold_ms = 30U;
    s_p.corner120_back_angle = 70.0f;
    s_p.corner120_back_inner = 0.2f;
    s_p.corner120_back_duty = 20.0f;
    s_p.corner120_straight_back_speed = 3.0f;
    s_p.corner120_straight_back_counts = 150U;
    s_p.corner120_straight_back_ms = 3000U;
    s_p.corner120_forward_speed = 3.25f;
    s_p.corner120_forward_steer = 2.5f;
    s_p.corner120_center_min_angle = 25.0f;

    s_p.corner90.brake_ms = 800U;
    s_p.corner90.stop = 1.0f;
    s_p.corner90.back_speed = 7.0f;
    s_p.corner90.back_creep = 3.0f;
    s_p.corner90.back_slow_counts = 50U;
    s_p.corner90.back_ms = 1800U;
    s_p.corner90.back_counts = 1500U;
    s_p.corner90.heading_kp = 0.15f;
    s_p.corner90.heading_max = 4.0f;
    s_p.corner90.back_brake_ms = 750U;
    s_p.corner90.turn_speed = 20.0f;
    s_p.corner90.inner = 0.2f;
    s_p.corner90.turn_duty = 140.0f;
    s_p.corner90.pivot_kp = 1.5f;
    s_p.corner90.pivot_dead = 2.0f;
    s_p.corner90.pivot_extra = 15.0f;
    s_p.corner90.turn_ms = 4000U;
    s_p.corner90.steer_max = 30.0f;
    s_p.corner90.steer_ramp = 35.0f;
    s_p.corner90.ramp = 1.0f;
    s_p.corner90.hold_ms = 30U;

    s_p.element_offset_ms = 300U;
    s_p.element_offset_counts = 180U;
    s_p.element_cross_ms = 300U;
    s_p.element_cross_counts = 180U;
    s_p.element_cross_hold_ms = 30U;
    s_p.element_cross_speed = 4.5f;
    s_p.element_cross_straight = 6.0f;
    s_p.element_search_speed = 2.5f;
    s_p.element_search_steer = 29.0f;
    s_p.element_search_turn_duty = 30.0f;
    s_p.element_lost_speed = 4.5f;
    s_p.element_ring_ms = 300U;
    s_p.element_ring_counts = 180U;
    s_p.element_ring_hold_ms = 30U;
    s_p.element_ring_slow = 4.5f;
    s_p.element_ring_exit_speed = 6.0f;
    s_p.element_ring_steer_max = 30.0f;
    s_p.element_ring_steer_ramp = 12.0f;
    s_p.element_offset_hold_ms = 30U;
    s_p.element_cross_ramp = 1.0f;
    s_p.element_cross_steer_ramp = 12.0f;
    s_p.element_ring_ramp = 1.0f;
}

void Line_Init(void)
{
    load_default_params();
    Line_Reset();
}

static void Line_Reset(void)
{
    s_last_ms = 0U;
    s_state_ms = 0U;
    s_pos_f = 0.0f;
    s_d_f = 0.0f;
    s_err_prev = 0.0f;
    s_steer_prev = 0.0f;
    s_head = 0.0f;
    s_slowdown = 0.0f;
    s_off_ms = 0U;
    s_recover_ms = 0U;
    s_search_flip = 0U;
    s_corner_sharp = 0U;
    s_flip_head = 0.0f;


    s_search_hint = 0;
    s_search_dir_used = 0;
    s_ring_side = 0;
    s_ring_mode = 0U;
    s_ring_hd = 0.0f;
    s_ring_ms = 0U;
    s_yaw_dps = 0.0f;            /* 清掉上一轮残留的角速度，否则复位后阻尼项会跳一下 */
    s_last_valid_mask = 0U;      /* 0 = 还没有历史，全白按真丢线处理 */

    s_lost_ms = 0U;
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
    s_st.err = 0.0f;
    s_st.p_term = 0.0f;
    s_st.d_term = 0.0f;
    s_st.y_term = 0.0f;
    s_st.h_term = 0.0f;
    s_st.last_valid_mask = 0U;
    s_st.gap = 0U;
    s_st.lost_ms = 0U;
    s_st.head_deg = 0.0f;
    s_st.recover_ms = 0U;
    s_st.off_ms = 0U;
    s_st.ring = 0U;
    s_st.element = LINE_E_NORMAL;
    s_st.element_first = 0U;
    s_st.element_seen = 0U;
    s_st.turn_duty = 0.0f;
    s_st.reset_speed = 0U;
    s_distance = s_heading = 0.0f;
    s_previous_mask = s_have_stable = 0U;
    s_center_ms = s_stopped_ms = 0U;
    s_corner90 = s_fast_corner = 0U;
    s_brake_next = LINE_E_BACK;
    s_outer_after_corner_pair = 0U;
    s_corner_locked = 0U;
    s_corner_clear_since = 0U;
    s_corner_clear_ms = 0U;
    s_sharp_ms = 0U;
    s_sharp_head = 0.0f;
}

void Line_Disable(void)
{
    Line_Reset();
}

uint8_t Line_IsEnabled(void)
{
    return s_st.enabled;
}

void Line_Start(uint32_t now_ms)
{
    Line_Reset();
    s_st.enabled = 1U;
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
    if (s_run_state != TRACK_RUN_STOPPING) {
        s_stop_speed = s_st.speed;
        s_stop_steer = s_st.steer;
    }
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

static uint8_t is_corner_maneuver(LineElementState state)
{
    return (state >= LINE_E_BRAKE && state <= LINE_E_TURN) ||
           state == LINE_E_BACK_STRAIGHT;
}

static void begin_element(LineElementState state, uint32_t now)
{
    s_st.element = state;
    s_element_ms = now;
    s_stage_distance = s_distance;
    s_stage_heading = s_heading;
    s_center_ms = 0U;
    s_stopped_ms = 0U;
    s_outer_after_corner_pair = 0U;
    if (state == LINE_E_TURN) {
        s_turn_entry_mask = s_st.mask;
    }
    if (is_corner_maneuver(state)) {
        s_st.reset_speed = 1U;
        s_steer_prev = 0.0f;
    }
}

static void brake_after_back(LineElementState next, uint32_t now)
{
    s_brake_next = next;
    begin_element(LINE_E_BRAKE, now);
}

static void resume_line(uint8_t mask, uint32_t now)
{
    if (s_corner_locked != 0U) {
        s_corner_clear_since = now;
        s_corner_clear_ms = 0U;
    }
    begin_element(LINE_E_NORMAL, now);
    s_st.reset_speed = 1U;
    s_search_flip = 0U;
    if (mask != 0U) {
        set_state(TRACK_ST_NORMAL, now);
        s_head = 0.0f;
        s_d_f = 0.0f;
        s_recover_ms = 0U;
    } else {
        set_state(TRACK_ST_LOST, now);
        s_search_hint = s_element_side;
        s_flip_head = s_head;
        s_corner_sharp = s_corner90;
    }
}

static const LineCornerParams *corner_params(void)
{
    return s_corner90 ? &s_p.corner90 : &s_p.corner120;
}

static uint8_t element_expired(uint32_t age, uint16_t ms, uint16_t counts)
{
    return age >= ms || abs_float(s_distance - s_stage_distance) >= (float)counts;
}

static uint8_t outer_only(uint8_t mask)
{
    return mask == 0x01U || mask == 0x10U;
}

static int8_t lost_direction(void)
{
    if (s_search_hint != 0) {
        return s_search_hint;
    }
    return s_pos_before_lost < -10 ? -1 : 1;
}

static void begin_lost_search(uint8_t last_mask, uint32_t now)
{
    s_st.element_first = s_st.element_seen = last_mask;
    s_element_side = last_mask == 0x01U ? -1 :
                     last_mask == 0x10U ? 1 : lost_direction();
    s_corner90 = s_fast_corner = 0U;
    s_brake_next = LINE_E_BACK;
    set_state(TRACK_ST_LOST, now);
    begin_element(LINE_E_SEARCH, now);
}

static uint8_t step_element(const PhotoState *photo, uint32_t now, uint32_t dt, uint8_t entered_lost,
                            float *speed, float *steer)
{
    uint8_t mask = photo->mask & PHOTO_MASK_ALL;
    uint8_t centered = (mask == 0x04U);
    uint8_t narrow = (centered || mask == 0x02U || mask == 0x08U);
    uint8_t inner = (narrow || mask == 0x06U || mask == 0x0CU);
    uint8_t corner = (mask == 0x03U || mask == 0x18U ||
                      mask == 0x0FU || mask == 0x1EU ||
                      mask_is_sharp_corner(mask) != 0U);
    uint32_t age = now - s_element_ms;
    const LineCornerParams *profile = corner_params();

    float travel = -(float)s_element_side * (s_heading - s_stage_heading);
    float turn_goal = s_p.element_turn90;
    uint8_t usable_line = mask != 0U && !outer_only(mask);

    switch (s_st.element) {
    case LINE_E_NORMAL:
    case LINE_E_OFFSET:
        if (s_corner_locked != 0U) {
            if (inner == 0U) {
                s_corner_clear_ms = 0U;
            } else if (s_corner_clear_ms < s_p.corner90.hold_ms) {
                s_corner_clear_ms = (uint16_t)(s_corner_clear_ms + dt);
            }
            if (s_corner_clear_ms >= s_p.corner90.hold_ms &&
                elapsed(now, s_corner_clear_since, s_p.element_corner_lock_ms)) {
                s_corner_locked = 0U;
            }
        }
        if (narrow != 0U) {
            s_stable_distance = s_distance;
            s_stable_heading = s_heading;
            s_have_stable = 1U;
        }
        /* Mark before searching; a reverse reference may be older than the last white frame. */
        uint8_t split = (photo->active == 2U && (mask & (uint8_t)(mask << 1U)) == 0U);
        if (mask != s_previous_mask &&
            ((corner != 0U && s_corner_locked == 0U) || split != 0U || mask == 0x1FU)) {
            s_entry_distance = s_have_stable ? s_stable_distance : s_distance;
            s_entry_heading = s_have_stable ? s_stable_heading : s_heading;
            s_st.element_first = s_st.element_seen = mask;
            s_element_side = (photo->pos < 0) ? -1 : (photo->pos > 0);
            s_corner90 = s_fast_corner = corner;
            s_ring_wide = 0U;
            s_brake_next = LINE_E_BACK;
            begin_element(corner ? LINE_E_CORNER : (split ? LINE_E_RING : LINE_E_CROSS), now);
        }
        if (mask == 0U && s_last_valid_mask != 0U &&
            (outer_only(s_previous_mask) || entered_lost)) {
            begin_lost_search(s_last_valid_mask, now);
        } else if (s_st.element == LINE_E_NORMAL && inner && !centered) {
            begin_element(LINE_E_OFFSET, now);
        } else if (s_st.element == LINE_E_OFFSET) {
            s_center_ms = centered ? (uint16_t)(s_center_ms + dt) : 0U;
            if (s_center_ms >= s_p.element_offset_hold_ms ||
                element_expired(age, s_p.element_offset_ms, s_p.element_offset_counts)) {
                begin_element(LINE_E_NORMAL, now);
            }
        }
        break;
    case LINE_E_CORNER:
    case LINE_E_RING:
        s_st.element_seen |= mask;
        if (inner && photo->pos != 0 && s_element_side == 0) {
            s_element_side = photo->pos < 0 ? -1 : 1;
        }
        s_center_ms = inner ? (uint16_t)(s_center_ms + dt) : 0U;
        if (s_st.element == LINE_E_RING && photo->active >= 3U) {
            s_ring_wide = 1U;
        }
        if (s_st.element_seen == PHOTO_MASK_ALL) {
            begin_element(LINE_E_CROSS, now);
        } else if (s_st.element == LINE_E_RING && photo->active >= 3U &&
                   corner != 0U &&
                   s_element_side == ((photo->pos < 0) ? -1 : 1) &&
                   s_corner_locked == 0U) {
            s_corner90 = s_fast_corner = 1U;
            begin_element(LINE_E_CORNER, now);
        } else if (s_st.element == LINE_E_CORNER) {
            uint8_t expired = element_expired(age, s_p.element_ms, s_p.element_counts);
            uint8_t started_with_pair = s_st.element_first == 0x03U || s_st.element_first == 0x18U;
            if (s_outer_after_corner_pair && mask == 0U) {
                begin_lost_search(s_previous_mask, now);
                break;
            }
            /* 11000/00011 followed by an outer-only reading can be ordinary drift.
             * Keep collecting evidence while the candidate window is open. */
            if (outer_only(mask) &&
                (s_outer_after_corner_pair ||
                 (started_with_pair && s_previous_mask == s_st.element_first))) {
                s_outer_after_corner_pair = 1U;
                s_fast_corner = 0U;
                if (expired) {
                    begin_element(LINE_E_NORMAL, now);
                }
                break;
            }
            s_outer_after_corner_pair = 0U;
            if ((mask == 0U && s_fast_corner != 0U &&
                 age <= s_p.element_fast_ms) ||
                (expired && s_center_ms < s_p.corner90.hold_ms)) {
                s_corner_locked = 1U;
                begin_element(LINE_E_BRAKE, now);
            } else if (expired) {
                s_search_hint = s_element_side;
                begin_element(LINE_E_NORMAL, now);
            } else if (mask != s_previous_mask) {
                s_fast_corner = 0U;
            }
        } else if (element_expired(age, s_p.element_ring_ms, s_p.element_ring_counts)) {
            if (s_ring_wide == 0U && s_element_side != 0 &&
                s_center_ms >= s_p.element_ring_hold_ms &&
                (s_ring_exit_ok == 0U ||
                    elapsed(now, s_ring_exit_ms, g_params.ring_cool_ms))) {
                s_ring_side = s_element_side;
                s_ring_mode = 1U;
                s_ring_hd = 0.0f;
                s_ring_ms = now;
                s_head = 0.0f;
            } else {
                s_search_hint = s_element_side;
            }
            begin_element(LINE_E_NORMAL, now);
        }
        break;
    case LINE_E_CROSS:
        s_center_ms = inner ? (uint16_t)(s_center_ms + dt) : 0U;
        if ((mask != 0x1FU && s_center_ms >= s_p.element_cross_hold_ms) ||
            element_expired(age, s_p.element_cross_ms, s_p.element_cross_counts)) {
            begin_element(LINE_E_NORMAL, now);
        }
        break;
    case LINE_E_SEARCH:
        if (usable_line) {
            resume_line(mask, now);
            s_search_hint = 0;
            s_recover_ms = LINE_RECOVER_MS;
        } else if (travel >= s_p.element_angle) {
            begin_element(LINE_E_BRAKE, now);
        }
        break;
    case LINE_E_BRAKE: {
        if (s_brake_next != LINE_E_BACK) {
            if (age >= profile->back_brake_ms) {
                if (s_brake_next == LINE_E_NORMAL) {
                    resume_line(mask, now);
                } else {
                    begin_element(s_brake_next, now);
                }
            }
            break;
        }
        uint8_t timed_out = age >= profile->brake_ms;
        uint8_t ready = (s_corner90 && timed_out)
            ? (s_wheel_l <= (int16_t)s_p.element_back_forward_max &&
               s_wheel_r <= (int16_t)s_p.element_back_forward_max)
            : (abs_float((float)s_wheel_l) <= profile->stop &&
               abs_float((float)s_wheel_r) <= profile->stop);
        if (ready) {
            s_stopped_ms = (uint16_t)(s_stopped_ms + dt);
        } else {
            s_stopped_ms = 0U;
        }
        if (s_stopped_ms >= profile->hold_ms || (!s_corner90 && timed_out)) {
            begin_element(LINE_E_BACK, now);
        }
        break;
    }
    case LINE_E_BACK: {
        if (!s_corner90) {
            if (-travel >= s_p.corner120_back_angle) {
                if (s_p.corner120_straight_back_counts != 0U) {
                    begin_element(LINE_E_BACK_STRAIGHT, now);
                } else {
                    brake_after_back(LINE_E_TURN, now);
                }
            } else if (age >= profile->back_ms ||
                       s_stage_distance - s_distance >= (float)profile->back_counts) {
                brake_after_back(LINE_E_NORMAL, now);
            }
            break;
        }
        /* A single spot or two adjacent spots can be the approach line.
         * Wide masks and split pairs can still belong to the junction. */
        uint8_t approach_line = photo->active == 1U ||
            (photo->active == 2U && (mask & (uint8_t)(mask << 1U)) != 0U);
        uint8_t found = approach_line && !corner;
        s_center_ms = found ? (uint16_t)(s_center_ms + dt) : 0U;
        if (s_center_ms >= profile->hold_ms) {
            brake_after_back(LINE_E_TURN, now);
        } else if (age >= profile->back_ms ||
                   abs_float(s_distance - s_stage_distance) >= (float)profile->back_counts) {
            resume_line(mask, now);
        }
        break;
    }
    case LINE_E_BACK_STRAIGHT:
        if (s_stage_distance - s_distance >= (float)s_p.corner120_straight_back_counts) {
            brake_after_back(LINE_E_TURN, now);
        } else if (age >= s_p.corner120_straight_back_ms) {
            brake_after_back(LINE_E_NORMAL, now);
        }
        break;
    case LINE_E_TURN: {
        if (!s_corner90) {
            /* Keep an unchanged opposite-side mask from backing out of the handoff. */
            if (mask != s_turn_entry_mask) {
                s_turn_entry_mask = 0U;
            }
            uint8_t past_center = (s_element_side > 0) ? 0x02U : 0x08U;
            if ((centered && travel >= s_p.corner120_center_min_angle) ||
                (mask == past_center && s_turn_entry_mask == 0U) ||
                age >= profile->turn_ms) {
                resume_line(mask, now);
                if (mask != 0U) {
                    s_search_hint = 0;
                }
            }
            break;
        }
        float dead = clampf(profile->pivot_dead, 0.0f, turn_goal * 0.25f);
        if (mask == 0U) {
            s_turn_entry_mask = 0U;
        }
        if (travel <= (float)s_p.element_turn90_min) {
            break;
        }
        /* Do not immediately take the line used to finish backing as the new line. */
        if ((mask != 0U && !corner &&
             (mask != s_turn_entry_mask || travel >= turn_goal - dead)) ||
            age >= profile->turn_ms) {
            resume_line(mask, now);
        }
        break;
    }
    default:
        break;
    }

    /* An observation can promote a split mask to 90° or a search to a turn. */
    profile = corner_params();
    float ramp = profile->ramp;
    if (s_st.element == LINE_E_NORMAL && s_st.reset_speed != 0U) {
        *speed = s_p.element_lost_speed;
        *steer = (mask == 0U) ? (float)s_element_side * s_p.search_steer
                             : (float)photo->pos * s_p.kp;
        return 1U;
    }
    switch (s_st.element) {
    case LINE_E_CORNER:
        *speed = s_p.element_speed;
        *steer = 0.0f;
        ramp = s_p.corner90.ramp;
        break;
    case LINE_E_RING:
        *speed = s_p.element_ring_slow;
        *steer = 0.0f;
        ramp = s_p.element_ring_ramp;
        break;
    case LINE_E_CROSS:
        *speed = s_st.element_first == 0x1FU
               ? s_p.element_cross_straight : s_p.element_cross_speed;
        ramp = s_p.element_cross_ramp;
        *steer = (inner && s_st.element_first != 0x1FU)
            ? clampf(*steer, -s_p.element_cross, s_p.element_cross) : 0.0f;
        break;
    case LINE_E_SEARCH:
        *speed = s_p.element_search_speed;
        *steer = (float)s_element_side * s_p.element_search_steer;
        break;
    case LINE_E_BACK: {
        float reverse = profile->back_speed;
        float remaining = s_corner90 ? s_distance - s_entry_distance
                                     : (float)profile->back_counts - (s_stage_distance - s_distance);
        if (remaining <= (float)profile->back_slow_counts) {
            reverse = clampf(profile->back_creep, 0.0f, reverse);
        }
        if (!s_corner90) {
            float inner_speed = clampf(s_p.corner120_back_inner, 0.0f, reverse);
            *speed = -0.5f * (reverse + inner_speed);
            /* Undo the heading change made by the initial forward search. */
            *steer = -(float)s_element_side * (reverse - inner_speed);
            break;
        }
        *speed = -reverse;
        /* Keep both target wheels nonpositive while correcting heading. */
        float limit = clampf(profile->heading_max, 0.0f, 2.0f * reverse);
        *steer = clampf((s_heading - s_entry_heading) * profile->heading_kp,
                        -limit, limit);
        break;
    }
    case LINE_E_BACK_STRAIGHT:
        *speed = -s_p.corner120_straight_back_speed;
        *steer = 0.0f;
        break;
    case LINE_E_TURN: {
        if (!s_corner90) {
            *speed = s_p.corner120_forward_speed;
            *steer = (float)s_element_side * s_p.corner120_forward_steer;
            break;
        }
        float inner_speed = clampf(profile->inner, 0.0f, profile->turn_speed);
        float dead = clampf(profile->pivot_dead, 0.0f, turn_goal * 0.25f);
        float goal = turn_goal;
        if (goal - dead <= (float)s_p.element_turn90_min) {
            goal = (float)s_p.element_turn90_min + dead + 1.0f;
        }
        if (centered == 0U && travel >= turn_goal - dead) {
            goal += profile->pivot_extra;
        }
        float max_diff = profile->turn_speed - inner_speed;
        float error = goal - travel;
        float diff = (error > dead)
                   ? clampf(error * profile->pivot_kp, 0.0f, max_diff) : 0.0f;
        /* Taper both forward wheel targets at the same ratio. */
        *speed = (max_diff > 0.0f)
               ? 0.5f * (profile->turn_speed + inner_speed) * (diff / max_diff) : 0.0f;
        *steer = (float)s_element_side * diff;
        break;
    }
    case LINE_E_BRAKE:
        *speed = 0.0f;
        *steer = 0.0f;
        return 1U;
    default:
        return 0U;
    }
    /* Apply the speed slew to the common target while keeping the steering
     * target independent. Zero selects immediate transition. */
    if (ramp > 0.0f && s_run_state == TRACK_RUN_ON &&
        !((s_st.element == LINE_E_CROSS && s_st.element_first == 0x1FU) ||
          s_st.element == LINE_E_TURN)) {
        float step = ramp * (float)dt * 0.1f;
        *speed = clampf(*speed, s_st.speed - step, s_st.speed + step);
    }
    return 1U;
}

void Line_Step(const PhotoState *photo, uint32_t now_ms)
{
    if (photo == 0) {
        return;
    }

    s_st.mask = photo->mask;
    s_st.active = photo->active;
    s_st.pos_raw = photo->pos;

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
        s_st.head_deg = s_head;
        s_st.recover_ms = s_recover_ms;
        s_st.off_ms = s_off_ms;
        s_st.ring = 0U;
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
    s_st.reset_speed = 0U;
    s_distance += 0.5f * ((float)s_wheel_l + (float)s_wheel_r);
    s_heading += s_yaw_dps * ((float)dt * 0.001f);

    /* ---------- 1. 记录最近一次有效位图 ---------- */
    if (photo->lost == 0U) {
        s_last_valid_mask = photo->mask;
    }
    s_st.last_valid_mask = s_last_valid_mask;

    /* 内侧探头后的全白可能是探头间隙，保留位置并标记诊断状态；
     * 连续时间仍由 lost_ms 统一计时，超时后进入搜索。 */
    uint8_t gap = 0U;
    uint8_t gap_shape = (s_p.element_table == 0U)
        ? ((s_last_valid_mask & 0x0EU) != 0U)
        : (s_last_valid_mask != 0U && (s_last_valid_mask & 0x11U) == 0U);
    if (photo->lost != 0U && gap_shape != 0U) {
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
        float magp = abs_float(s_pos_f);

        if (magp < (float)s_p.pos_dead) {
            s_head *= LINE_HEAD_LEAK;              /* 居中：慢泄漏，τ≈2s */
        }

        /* 长时间大偏差 = 正在过弯。此时朝向项只会拖后腿：
         * 实测 POS=50 时 PP=8.0 被 PH=-7.2 抵消到 STEER=-0.3，
         * POS=100 时 PP=16.0 被 PH=-12.6 抵消到 STEER=2.9。
         * 直道上 |pos|>40 只是路过，到不了 400ms，所以不受影响。 */
        /* 判据收紧到 75：直道纠偏本身就会在 |pos|=50 上停超过 400ms，
         * 用 40 会把直道误判成过弯（实测 PP 从 8 变 16、PH 被清掉，
         * 直道立刻失去回正能力）。75 只有真到外侧传感器才算。 */
        if (magp >= 75.0f) {
            if (s_off_ms < 60000U) {
                s_off_ms = (uint16_t)(s_off_ms + dt);
            }
        } else {
            s_off_ms = 0U;
        }
        if (s_recover_ms > 0U) {
            s_recover_ms = (dt >= s_recover_ms) ? 0U
                                               : (uint16_t)(s_recover_ms - dt);
        }
        /* 丢线期间绝对不清：搜索时位置冻结在 ±100、一直 >= 75，
         * 若照常衰减，车在搜索里转的 90° 会被抹掉，
         * 重新扫到线时就只剩残值，反转回正根本发不出来。 */
        if (s_st.state != TRACK_ST_LOST && s_off_ms > 400U) {
            s_head *= LINE_HEAD_CURVE_DECAY;       /* τ≈200ms，弯道上让位给 PP */
        }
    }

    /* 短暂无线按探头间隙处理，位置保持；持续无线仍进入搜索，避免永久冻结。 */
    if (photo->lost != 0U) {
        if (s_lost_ms < 60000U) {
            s_lost_ms = (uint16_t)(s_lost_ms + dt);
        }
    } else {
        s_lost_ms = 0U;
    }

    /* ---------- 7. 状态迁移 ---------- */
    uint8_t entered_lost = 0U;
    if (s_st.state == TRACK_ST_NORMAL) {
        if ((s_st.element == LINE_E_NORMAL || s_st.element == LINE_E_OFFSET) &&
            s_lost_ms >= s_p.lost_ms) {
            s_pos_before_lost = (int16_t)s_pos_f;
            /* 用最后一次有效位图判断弯型：三路连压同侧才按直角弯的 135° 掉头。 */
            s_corner_sharp = (s_corner_locked == 0U) && mask_is_sharp_corner(s_last_valid_mask);
            set_state(TRACK_ST_LOST, now_ms);
            entered_lost = 1U;
            /* 掉头以"进 LOST 那一刻的朝向"为起点。 */
            s_flip_head = s_head;
            s_search_flip = 0U;
        }
    } else {
        /* 120° recovery decides which masks count as reacquisition. */
        if (photo->lost == 0U && s_st.element != LINE_E_SEARCH &&
            (s_corner90 || !is_corner_maneuver(s_st.element))) {
            /* 扫线时线是出现在最外侧探头（0x01 / 0x10）的：
             * 说明刚才已经扫过头了，下一次再丢线要往反方向找。
             * 这就是"找到 10000 / 00001 就反打"的实现 —— 立即把搜索方向翻过来，
             * 同时以当前朝向作为新的翻转基准。 */
            if ((photo->mask & 0x11U) != 0U) {
                /* 扫过头了：下次丢线往反方向找。
                 * 注意不能写 s_search_flip —— 它下面几行就被清零，进 LOST 时也会清零。 */
                s_search_hint = (int8_t)((s_search_dir_used != 0) ? -s_search_dir_used : 0);
                s_flip_head = s_head;
            } else {
                s_search_hint = 0;      /* 正常扫回线，方向不改 */
            }
            set_state(TRACK_ST_NORMAL, now_ms);
            /* 刚扫回线的瞬间，位置是扫掠过程的瞬时值（会从 -100 甩到 +100），
             * 不可信；朝向才是真实的。接下来 900ms 内让朝向项主导。 */
            s_recover_ms = LINE_RECOVER_MS;
            s_search_flip = 0U;
        }
    }

    /* ---------- 8. 输出 ---------- */
    float steer = 0.0f;
    float speed = s_p.speed_base;
    uint8_t hard_stop = 0U;

    /* ---------- 8.0 环岛识别：位图里有没有"洞" ---------- */
    if (s_p.element_table == 0U) {
        uint8_t m = photo->mask;
        uint8_t lo = 0xFFU, hi = 0U, cnt = 0U;
        for (uint8_t i = 0U; i < 5U; ++i) {
            if ((m & (uint8_t)(1U << i)) != 0U) {
                if (lo == 0xFFU) {
                    lo = i;
                }
                hi = i;
                ++cnt;
            }
        }
        /* 跨度 > 亮的位数 说明中间有断开 = 两条线（Y 字入口）。
         * 2026-11-22 曾放宽成 cnt>=2，结果在弯道/十字斜穿时（例如 0x1D）
         * 就误触发，车提前强转、拐出去又拐回来。回退到"恰好 2 路压线"，
         * 这一版在实车上确认能正确进环。 */
        uint8_t two_group = (cnt == 2U && (uint8_t)(hi - lo + 1U) > cnt) ? 1U : 0U;
        int8_t side = ((m & 0x01U) != 0U) ? (int8_t)-1
                    : (((m & 0x10U) != 0U) ? (int8_t)1 : (int8_t)0);
        /* 0x11 是两个最外侧同时压线，分不出往哪边拐，不当作环岛。 */
        if ((m & 0x11U) == 0x11U) {
            side = 0;
        }

        /* 出环后要冷却一段时间再允许重新识别：否则车刚跑完一圈回到同一个
         * Y 口会立刻又进去。实车实测需要 30 秒量级。 */
        if (s_ring_mode == 0U &&
            ((s_ring_exit_ok == 0U) ||
             ((uint32_t)(now_ms - s_ring_exit_ms) >= g_params.ring_cool_ms)) &&
            s_st.state == TRACK_ST_NORMAL && two_group != 0U && side != 0) {
            s_ring_side = side;
            s_ring_mode = 1U;   /* 检测到 Y 口立刻进入"纯陀螺跑圆" */
            s_ring_hd = 0.0f;
            s_ring_ms = now_ms;
            s_head = 0.0f;      /* 进场后重新计朝向，避免旧积分干扰 */
        }
    }

    if (s_ring_mode == 1U) {
        /* ---------- 环岛内：完全忽略光电，纯陀螺跑一个圆 ----------
         * 检测到 Y 口后不再找线，按给定半径跑满 360°，然后退出重新找线。
         *
         * 半径换算：圆周运动要求 v_r - v_l = ω·W，ω = v/R
         *   -> 速差 = v · W / R     （只需轮距/半径之比，不需要 cpm）
         * 方向：side<0 表示线在左边 -> 向左转（速差为正）。
         *
         * 早先的实现有两个问题：
         *   ① 进场强转 steer = side * …,side=-1 时 steer<0 = 右转，
         *      与环内模式对 side<0 的"左转"预期相反 —— 进环方向就是反的；
         *   ② 进场按里程计时，满舵下转过头约 40°。 */
        float dif;
        float turned = s_yaw_dps * ((float)dt * 0.001f);

        s_ring_hd += turned;

        speed = (s_p.element_table == 0U || abs_float(s_ring_hd) < s_p.element_ring_entry)
              ? g_params.ring_speed : s_p.element_ring_speed;
        dif = speed *
              (g_params.map_track_mm / ((g_params.ring_radius_mm > 50.0f)
                                         ? g_params.ring_radius_mm : 50.0f));
        /* 方向：实车实测 side 的映射与"线在哪边"相反（传感器位序），
         * 左环岛被跑成了右环岛，因此这里取反。 */
        steer = (s_ring_side < 0) ? -dif : dif;

        /* 跑满 360°（或超时）→ 进入"盲走直行"阶段：
         * 继续忽略光电走 ring_straight_ms（默认 3 秒），把车带离 Y 口，
         * 然后再交回普通循迹重新找线。否则一出环就立刻又看到 Y 口。 */
        {
            float mag = abs_float(s_ring_hd);
            if ((mag >= ((s_p.element_table == 0U) ? 360.0f : (float)s_p.element_ring_deg)) ||
                ((uint32_t)(now_ms - s_ring_ms) >= g_params.ring_timeout_ms)) {
                s_ring_mode = 2U;          /* 2 = 盲走直行 */
                s_ring_ms = now_ms;
            }
        }
    } else if (s_ring_mode == 2U) {
        /* ---------- 出环盲走：不找线，直行一小段 ---------- */
        steer = 0.0f;
        speed = s_p.element_table != 0U ? s_p.element_ring_exit_speed : s_p.speed_base;
        if ((uint32_t)(now_ms - s_ring_ms) >= g_params.ring_straight_ms) {
            s_ring_mode = 0U;
            s_ring_exit_ms = now_ms;
            s_ring_exit_ok = 1U;
            s_head = 0.0f;
            s_lost_ms = 0U;
            set_state(TRACK_ST_NORMAL, now_ms);
        }
    } else if (s_st.state == TRACK_ST_NORMAL) {
        float mag = abs_float(err);

        /* 与参考对齐：P 和 D 都用「死区后的偏差」（见第 4/5 步）。
         *
         * 陀螺项不在这份参考里 —— TAOtao 的车上没有陀螺，它的转向量只有
         * 比例项 + 偏差差分。陀螺项来自平衡车转向环参考
         * 「PWM = Kp×偏差 + Kd×陀螺仪 Z 轴角速度」，是为平衡车加的。
         * 不想要它就把 L_KDYAW 设成 0，剩下的结构就和参考一致了。 */
        s_st.err = err;
        /* 粗档增益：偏差大时 Kp 翻倍（参考 main.c:19~20 的分段比例系数）。 */
        {
            /* 增益分层【取最大值】而不是相乘。
             * 原来粗档 ×2、过弯 ×2、急弯 ×2 会叠成 8 倍，
             * 实测 |pos|=100 时 PP 到 24，过完 120° 一扫回线就冲到对面，
             * 在 ±100 之间来回抽（表现为"被后面的十字带偏"）。
             * 取最大值后最高 2 倍，PP 减半到 12。 */
            float kp_gain = (mag > LINE_COARSE_POS) ? LINE_COARSE_GAIN : 1.0f;
            if ((s_off_ms > 400U) && (LINE_CURVE_GAIN > kp_gain)) {
                kp_gain = LINE_CURVE_GAIN;      /* 确认在过弯 */
            }
            float kp_eff = s_p.kp * kp_gain;
            /* 宽掩码（>=4 路压线）= 十字/宽线斜穿，不是弯道：
             *  0x1F 质心为 0 -> 直行；0x1E/0x0F 质心偏一侧 -> 小幅修正。
             * 原来 0x1F & 0x1C == 0x1C，十字会被当成 90 度急弯，
             * P 加倍、掉头阈值还变成 135 度，十字自然跑不好。 */
            if (s_p.element_table == 0U && mask_is_sharp_corner(photo->mask) != 0U) {
                if (LINE_SHARP_GAIN > kp_gain) {
                    kp_eff = s_p.kp * LINE_SHARP_GAIN;   /* 三路连压同侧 = 90° 直角弯 */
                }
                /* 新一次急弯判据：记录触发瞬间的朝向。
                 * 上一次判据已经超时（不是连续同一个弯）才重新记录。 */
                if ((uint32_t)(now_ms - s_sharp_ms) > s_p.sharp_cancel_ms) {
                    s_sharp_head = s_head;
                }
                s_corner_sharp = 1U;            /* 掉头阈值用 135° */
                s_sharp_ms = now_ms;
            } else if (s_p.element_table == 0U && photo->active >= 4U) {
                /* 时序防误触发：刚出现过 0x07/0x1C，紧接着变成宽掩码 = 十字斜穿。
                 * 取消判定之外，还要把"误触发这段时间里转过去的角度"还回去 ——
                 * 否则车已经按 90° 弯转弯了，只把标志清掉，多转的角度还在，
                 * 车头就歪了，接着按宽掩码的质心去修正也纠不回来。
                 * 做法：把朝向积分退回触发瞬间的值，PH 项自然会反打回来。 */
                if ((uint32_t)(now_ms - s_sharp_ms) <= s_p.sharp_cancel_ms) {
                    s_corner_sharp = 0U;
                    s_head = s_sharp_head;
                }
            } else if (((photo->mask & 0x1FU) == 0x03U) ||
                       ((photo->mask & 0x1FU) == 0x18U)) {
                if (LINE_MID_CURVE_GAIN > kp_gain) {
                    kp_eff = s_p.kp * LINE_MID_CURVE_GAIN;  /* 两路连压 = 120° 弯 */
                }
            }
            {
                /* 车头歪太多：位置不可信，让朝向项主导，避免 PP/PH 对冲僵持。 */
                float hd = abs_float(s_head);
                if (hd > LINE_HEAD_DOMINATE_DEG) {
                    kp_eff *= LINE_HEAD_DOMINATE_PGAIN;
                }
            }
            if (s_recover_ms > 0U) {
                /* 窗口内 P 项从 0.15 线性回到 1.0。
                 * 原来是恒 0.15、到期一步跳回 1.0，那一下突跳会把车踢到对面，
                 * 剩下的左右摇摆就是它。线性恢复后接缝处不跳。 */
                float t = 1.0f - ((float)s_recover_ms / (float)LINE_RECOVER_MS);
                kp_eff *= LINE_RECOVER_PGAIN
                        + (1.0f - LINE_RECOVER_PGAIN) * t;
            }
            s_st.p_term = kp_eff * err;
        }
        s_st.d_term = s_p.kd * s_d_f;
        s_st.y_term = s_p.kd_yaw * s_yaw_dps;
        /* 朝向项：把「为了追线攒下的转角」在回正时还回去。
         * 位置项在中心本来就是 0，这一项是唯一能在 00100 出力的，
         * 也就是用户要的「到中心就反转回正」。 */
        s_st.h_term = LINE_HEAD_GAIN * s_head;
        if (photo->active >= 4U) {
            /* 宽掩码：位置读数不可信（11111 算出来是 0），加大朝向项。 */
            s_st.h_term *= LINE_WIDE_HEAD_GAIN;
        }
        steer = s_st.p_term + s_st.d_term + s_st.y_term + s_st.h_term;

        /* 弯道减速：与参考一致 —— 目标减速量与 |pos| 成正比（连续，不分档），
         * 加深立即生效、释放每拍只放一小步，避免出弯时速度突然跳变。 */
        {
            float mag_c = (mag > 100.0f) ? 100.0f : mag;
            float slow_target = s_p.speed_base * LINE_SLOWDOWN_MAX * (mag_c / 100.0f);

            if (slow_target > s_slowdown) {
                s_slowdown = slow_target;          /* 进弯：立刻减到位 */
            } else {
                s_slowdown -= LINE_SLOWDOWN_RELEASE * ((float)dt / 10.0f);
                if (s_slowdown < slow_target) {
                    s_slowdown = slow_target;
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
        /* 丢线：沿最后一次偏移方向一直转，中途不放弃。
         *
         * 转弯半径只由差速比值决定（R = 轮距 / 比值），跟速度无关，
         * 所以「找不回来」缺的是时间而不是力 —— 一直扫才可能把线扫回视野。
         * 速度保持 1.0×base：圆一样小，但每秒扫过的弧更短，横向跑得更少。
         *
         * 保底：真的跑出赛道时会一直画圈，所以超过 search_timeout_ms 就
         * 「停车 + 原地平衡」，而不是归零转向继续往前爬（那是最糟的组合：
         * 既看不见线又还在跑）。 */
        int8_t dir = lost_direction();
        /* 掉头判据：以"进 LOST 那一刻的朝向"为基准，转够一个阈值就翻一次方向。
         *
         * 2026-11-22 这里曾经是"可反复翻"（翻够角度再翻回来），
         * 那是为了配合旧的环岛逻辑（环内靠光电找线）。环岛已改成
         * 纯陀螺跑圆、不再依赖找线，反复翻只会让车在找不到线时来回打转，
         * 所以改回【只翻一次】：翻过去之后就朝那个方向一直扫，
         * 直到找到线或 search_timeout_ms 超时停车。 */
        {
            float delta = abs_float(s_head - s_flip_head);
            float flip = (s_corner_sharp != 0U) ? s_p.flip_sharp_deg
                                               : s_p.flip_gentle_deg;
            if (delta >= flip) {
                s_search_flip = 1U;
            }
        }
        if (s_search_flip != 0U) {
            dir = (int8_t)(-dir);
        }
        s_search_dir_used = dir;    /* 记下本次实际搜索方向 */
        uint8_t timed_out = elapsed(now_ms, s_state_ms, s_p.search_timeout_ms);
        if (timed_out != 0U && s_p.element_table != 0U) {
            dir = (int8_t)-dir;
            s_search_dir_used = dir;
            s_search_hint = dir;
            s_search_flip = 0U;
            s_flip_head = s_head;
            s_state_ms = now_ms;
        }
        if (timed_out != 0U && s_p.element_table == 0U) {
            steer = 0.0f;
            speed = 0.0f;                 /* 停车原地平衡，等人工干预 */
            hard_stop = 1U;
        } else {
            steer = (float)dir * s_p.search_steer;
            /* 原地转的角速度 = 外轮速度 / 轮距，所以搜索时速度太低反而转不快。
             * 实测 0.3×base 时外轮只有 5 counts/10ms，转 60° 要 2~3 秒，
             * 车都转到快和黑带垂直才扫到线。保持 1.0×base。 */
            speed = (s_p.element_table != 0U)
                  ? s_p.element_lost_speed : s_p.speed_base;
        }
    }

    if (s_p.element_table != 0U && s_run_state == TRACK_RUN_STOPPING) {
        speed = (s_stop_from > 0.0f) ? s_stop_speed / s_stop_from : 0.0f;
        steer = (s_stop_from > 0.0f) ? s_stop_steer / s_stop_from : 0.0f;
        hard_stop = 0U;
    } else if (s_p.element_table != 0U && s_st.enabled != 0U && s_ring_mode == 0U &&
               s_st.ring == 0U) {
        if (step_element(photo, now_ms, dt, entered_lost, &speed, &steer) != 0U) {
            hard_stop = 0U;
        }
    }
    s_previous_mask = (s_ring_mode == 0U && s_st.ring == 0U) ? photo->mask : 0U;

    /* ---------- 6. 斜坡缩放 + 限幅 + 斜率限制 ---------- */
    speed *= s_run_scale;
    steer *= s_run_scale;

    /* 关键：差速必须小于目标速度，保证两个轮子都还在前进方向。
     * 加法叠加时如果不约束，「ave - dif/2」会把一个轮子推成反转，
     * 实测表现就是「一轮后转、另一轮不动，车原地拧」。
     *
     * 比值决定内轮还能剩多少速度：内轮 = ave×(1 − 比值/2)。
     *   0.8 -> 内轮 0.6×ave（太保守，边缘 44% 转向力被扔掉）
     *   1.4 -> 内轮 0.3×ave
     *   1.9 -> 内轮 0.05×ave（几乎停住，弯道用）
     *   2.0 -> 内轮 0，是理论极限（内轮反转）
     *
     * 2026-11-21 弯道实测：进弯瞬间 PP 到 16.0，但 1.4×5.5 只给 7.7，
     * 一半转向力被削掉，车转不够角度就冲出去了。所以放到 1.9。
     * 内轮还剩 5% 速度，不是完全停转，避免平衡车瞬间失去前进速度。
     * 太大表现为「一个轮反转、另一个不动，车原地拧」，那时往回收。 */
    if (speed > 0.0f && s_st.element != LINE_E_TURN) {
        /* 弯道里允许更大的差速：内轮可以短暂反转，靠"原地转"把角度转够。 */
        /* 丢线搜索时也用大比值：那是原地转，内轮可以反转。 */
        /* 宽掩码（十字）不算急弯，避免差速比被放大到弯道级别 */
        uint8_t mask = (uint8_t)(photo->mask & PHOTO_MASK_ALL);
        uint8_t sharp = (uint8_t)(mask_is_sharp_corner(mask) != 0U ||
                                  (mask == 0x03U) || (mask == 0x18U));
        float ratio = ((s_off_ms > 400U) || (s_st.state == TRACK_ST_LOST) ||
                       (sharp != 0U) || (s_ring_mode != 0U))
                    ? LINE_CURVE_DIFF_RATIO : 1.9f;
        float lim = speed * ratio;
        steer = clampf(steer, -lim, lim);
    }

    float steer_max = s_p.steer_max;
    float steer_ramp = s_p.steer_ramp;
    if (s_p.element_table != 0U && s_run_state != TRACK_RUN_STOPPING) {
        if (s_ring_mode != 0U || s_st.ring != 0U || s_st.element == LINE_E_RING) {
            steer_max = s_p.element_ring_steer_max;
            steer_ramp = s_p.element_ring_steer_ramp;
        } else if (s_st.element == LINE_E_CROSS) {
            steer_max = s_p.element_cross;
            steer_ramp = s_p.element_cross_steer_ramp;
        } else if (s_st.element == LINE_E_CORNER || s_st.element == LINE_E_SEARCH ||
                   is_corner_maneuver(s_st.element)) {
            const LineCornerParams *profile = corner_params();
            steer_max = profile->steer_max;
            steer_ramp = profile->steer_ramp;
        }
    }
    steer = clampf(steer, -steer_max, steer_max);
    if (hard_stop != 0U) {
        steer = 0.0f;
        s_steer_prev = 0.0f;
    } else {
        float step = steer_ramp * ((float)dt / 10.0f);
        if (step > 0.0f) {
            steer = clampf(steer, s_steer_prev - step, s_steer_prev + step);
        }
        if (s_p.element_table != 0U) {
            steer = clampf(steer, -steer_max, steer_max);
        }
        if (s_st.element == LINE_E_TURN) {
            /* The ramp can retain older steering while speed falls. */
            steer = clampf(steer, -2.0f * speed, 2.0f * speed);
        } else if (!s_corner90 && s_st.element == LINE_E_BACK) {
            steer = clampf(steer, 2.0f * speed, -2.0f * speed);
        }
        s_steer_prev = steer;
    }

    if (s_st.enabled == 0U) {
        steer = 0.0f;
        speed = 0.0f;
    }

    if (s_st.element == LINE_E_BRAKE &&
        s_run_state != TRACK_RUN_STOPPING) {
        steer = 0.0f;
        speed = 0.0f;
        s_steer_prev = 0.0f;
    }
    if (s_st.element == LINE_E_SEARCH) {
        s_st.turn_duty = s_p.element_search_turn_duty;
    } else if (s_st.element == LINE_E_BACK && !s_corner90) {
        s_st.turn_duty = s_p.corner120_back_duty;
    } else {
        s_st.turn_duty = s_st.element == LINE_E_TURN ? corner_params()->turn_duty : 0.0f;
    }
    s_st.pos = (int16_t)s_pos_f;
    s_st.steer = steer;
    s_st.speed = speed;
    s_st.gap = (gap != 0U && s_st.state == TRACK_ST_NORMAL) ? 1U : 0U;
    s_st.lost_ms = s_lost_ms;
    s_st.head_deg = s_head;
    s_st.recover_ms = s_recover_ms;
    s_st.off_ms = s_off_ms;
    s_st.ring = (s_ring_mode != 0U) ? 1U : 0U;
}

const LineStatus *Line_Get(void)
{
    return &s_st;
}

LineParams *Line_GetParams(void)
{
    return &s_p;
}
