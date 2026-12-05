#include "balance.h"
#include "app_config.h"
#include "main.h"
#include "param.h"
#include "pid.h"
#include <math.h>

static Pid s_angle_pid;
static Pid s_speed_pid;
static Pid s_turn_pid;

static BalanceOutput s_out;
static uint8_t s_enabled;
static uint8_t s_why = BAL_WHY_NONE;

/* PID 可视化用：记录各环最后一次实际更新的时刻（ms）。 */
static uint32_t s_angle_ms, s_speed_ms;

/* 短时测试：到时自动失效，回到正常目标。 */
static uint8_t  s_speed_test_active;
static uint32_t s_speed_test_end;
static float    s_speed_test_val;
static uint8_t  s_turn_test_active;
static uint32_t s_turn_test_end;
static float    s_turn_test_val;
static float    s_pivot_test_pwm;
enum { TURN_TEST_DIFF = 1, TURN_TEST_PIVOT };

static uint8_t  s_line_mode;
static float    s_line_steer;
static float    s_yaw_dps;      /* 陀螺偏航角速度，°/s，逆时针为正 */
static float    s_line_speed;
static float    s_line_turn_limit;
static BalanceLineTurnMode s_line_turn_mode;
static float    s_pos_mm;

/* 转向环「空载」计时（毫秒）：目标速差持续为 0 的累计时间。 */
static uint16_t s_turn_idle_ms;

/* 目标速差小于这个值就算「没有转向需求」（单位 counts/10ms）。
 * 编码器速度差本身有 1~3 计数的量化噪声，比它小的目标没有意义。 */
#define TURN_IDLE_EPS   0.5f
/* 空载持续这么久就把转向环复位并锁 0；有真实需求时当场恢复闭环。 */
#define TURN_IDLE_MS    200U

/* 2026-11-28 曾在此加过"双轮均衡环"（W_RATIO/W_MAX），用户要求删除，已移除。 */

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

static float turn_limit(float average)
{
    if (s_line_turn_mode == BAL_LINE_TURN_DEFAULT) {
        return g_params.turn_out_max;
    }
    if (s_line_turn_mode == BAL_LINE_TURN_SEARCH) {
        return s_line_turn_limit;
    }

    float available = 2.0f * (g_params.motor_duty_max -
                             ((average < 0.0f) ? -average : average));
    return clampf(available, 0.0f, s_line_turn_limit);
}

/* 每个周期把可调参数同步进 PID 结构，支持蓝牙在线整定。 */
static void balance_sync_params(void)
{
    s_angle_pid.Kp = g_params.angle_kp;
    s_angle_pid.Ki = g_params.angle_ki;
    s_angle_pid.Kd = g_params.angle_kd;
    s_angle_pid.ErrorIntMax = g_params.angle_integral_max;
    s_angle_pid.ErrorIntMin = -g_params.angle_integral_max;
    s_angle_pid.OutMax = g_params.motor_duty_max;
    s_angle_pid.OutMin = -g_params.motor_duty_max;
    s_angle_pid.OutOffset = g_params.angle_out_offset;
    s_angle_pid.OutSoftZone = g_params.angle_out_soft_zone;

    s_speed_pid.Kp = g_params.speed_kp;
    s_speed_pid.Ki = g_params.speed_ki;
    s_speed_pid.Kd = g_params.speed_kd;
    s_speed_pid.ErrorIntMax = g_params.speed_integral_max;
    s_speed_pid.ErrorIntMin = -g_params.speed_integral_max;
    s_speed_pid.OutMax = g_params.speed_out_max;
    s_speed_pid.OutMin = -g_params.speed_out_max;
    s_speed_pid.OutOffset = 0.0f;

    s_turn_pid.Kp = g_params.turn_kp;
    s_turn_pid.Ki = g_params.turn_ki;
    s_turn_pid.Kd = g_params.turn_kd;
    s_turn_pid.ErrorIntMax = g_params.turn_integral_max;
    s_turn_pid.ErrorIntMin = -g_params.turn_integral_max;
    s_turn_pid.OutMax = turn_limit(s_angle_pid.Out);
    s_turn_pid.OutMin = -s_turn_pid.OutMax;
    s_turn_pid.OutOffset = 0.0f;
}

/* 速度一阶低通状态（启用时复位，保证每次使能从实测值起步） */
static float s_ave_f = 0.0f;
static float s_dif_f = 0.0f;
static float s_creep_prev_speed;
static uint8_t s_filt_init = 0U;

void Balance_Init(void)
{
    Pid_Init(&s_angle_pid);
    Pid_Init(&s_speed_pid);
    Pid_Init(&s_turn_pid);
    s_line_turn_limit = 0.0f;
    s_line_turn_mode = BAL_LINE_TURN_DEFAULT;

    balance_sync_params();

    s_out.speed_out = 0.0f;
    s_out.turn_out = 0.0f;
    s_out.left = 0;
    s_out.right = 0;

    s_enabled = 0U;
    s_why = BAL_WHY_NONE;
    s_line_mode = 0U;
    s_line_steer = 0.0f;
    s_line_speed = 0.0f;
    s_pos_mm = 0.0f;
    s_speed_test_active = 0U;
    s_turn_test_active = 0U;
    s_turn_idle_ms = 0U;
}

void Balance_Enable(void)
{
    Balance_ResetSpeedFeedback();
    Pid_Reset(&s_angle_pid);
    Pid_Reset(&s_speed_pid);
    Pid_Reset(&s_turn_pid);
    s_speed_test_active = 0U;
    s_turn_test_active = 0U;
    s_turn_idle_ms = 0U;
    /* 重新使能时把上一轮的输出清干净，避免 PID 曲线出现上一次运行的残值。 */
    s_out.speed_out = 0.0f;
    s_out.turn_out = 0.0f;
    s_out.left = 0;
    s_out.right = 0;
    s_why = BAL_WHY_NONE;
    s_enabled = 1U;
}

void Balance_DisableWithReason(uint8_t why)
{
    s_enabled = 0U;
    s_why = why;
    s_speed_test_active = 0U;
    s_turn_test_active = 0U;
    s_turn_idle_ms = 0U;
}

void Balance_Disable(void)
{
    Balance_DisableWithReason(BAL_WHY_USER);
}

uint8_t Balance_IsEnabled(void)
{
    return s_enabled;
}

uint8_t Balance_GetDisableReason(void)
{
    return s_why;
}

void Balance_StartSpeedTest(float speed, uint32_t ms)
{
    Balance_CancelPivotTest();
    s_speed_test_val = speed;
    s_speed_test_end = HAL_GetTick() + ms;
    s_speed_test_active = 1U;
}

void Balance_StartTurnTest(float target, uint32_t ms, float pivot_pwm)
{
    if (pivot_pwm != 0.0f || s_turn_test_active == TURN_TEST_PIVOT) Balance_ResetSpeedLoop();
    s_turn_test_val = target;
    s_pivot_test_pwm = target > 0.0f ? pivot_pwm : -pivot_pwm;
    s_turn_test_end = HAL_GetTick() + ms;
    s_turn_test_active = pivot_pwm != 0.0f ? TURN_TEST_PIVOT : TURN_TEST_DIFF;
}

void Balance_CancelPivotTest(void)
{
    if (s_turn_test_active == TURN_TEST_PIVOT) Balance_ResetSpeedLoop();
}

float Balance_PivotTestStep(float yaw_delta, uint8_t permitted)
{
    if (s_turn_test_active != TURN_TEST_PIVOT) return 0.0f;
    s_turn_test_val += yaw_delta;
    if (!permitted || s_turn_test_val * s_pivot_test_pwm <= 0.0f ||
        (int32_t)(HAL_GetTick() - s_turn_test_end) >= 0) {
        Balance_ResetSpeedLoop();
        return 0.0f;
    }
    return s_pivot_test_pwm;
}

void Balance_SetLineMode(uint8_t on)
{
    s_line_mode = (on != 0U) ? 1U : 0U;
    if (s_line_mode == 0U) {
        s_line_steer = 0.0f;
        s_line_speed = 0.0f;
    }
}

/* 循迹差速现在是「左右轮目标速差」，单位 counts/10ms，不是占空比。
 * 限幅已经在 line_track 做过，这里不再重复钳位。 */
void Balance_SetLineSteer(float speed_diff)
{
    s_line_steer = speed_diff;
}

void Balance_SetMode3Motion(float speed, float steer)
{
    s_line_speed = isfinite(speed) ? speed : 0.0f;
    s_line_steer = isfinite(steer) ? steer : 0.0f;
}

static float s_line_cpm;
static float s_line_track_mm;
static float s_creep_i = -1.0f;
static float s_creep_over;
static float s_creep_brake_kp;
static float s_creep_brake_ki;

void Balance_SetLineCalibration(float cpm, float track_mm, float creep_i, float creep_over)
{
    s_line_cpm = cpm;
    s_line_track_mm = track_mm;
    s_creep_i = creep_i;
    s_creep_over = creep_over;
}

void Balance_SetCreepBrake(float kp, float ki)
{
    s_creep_brake_kp = kp;
    s_creep_brake_ki = ki;
}

void Balance_SetLineTurnLimit(BalanceLineTurnMode mode, float duty)
{
    s_line_turn_mode = mode;
    s_line_turn_limit = duty;
}

void Balance_ResetSpeedLoop(void)
{
    Pid_Reset(&s_speed_pid);
    Pid_Reset(&s_turn_pid);
    s_out.speed_out = 0.0f;
    s_out.turn_out = 0.0f;
    s_pos_mm = 0.0f;
    s_speed_test_active = s_turn_test_active = 0U;
}

void Balance_ResetSpeedFeedback(void)
{
    s_filt_init = 0U;
    s_creep_prev_speed = 0.0f;
}

void Balance_SetLineSpeed(float speed)
{
    s_line_speed = clampf(speed, -60.0f, 60.0f);
}

void Balance_SetYawRate(float dps)
{
    s_yaw_dps = dps;
}

/* ------------------------------------------------------------------
 * 角度环（100Hz）：对应江协 TIM1 中断里 Count0>=10 的那一段
 * ------------------------------------------------------------------ */
void Balance_AngleStep(float pitch_deg)
{
    balance_sync_params();

    /* 与江协一致：没在运行时完全不碰 PID。
     * 注意 GET 在 EN=0 时 OUT 会显示 0，这是对齐后的预期行为
     * （要看作动时的预期输出，先 ENABLE 再 GET）。 */
    if (s_enabled == 0U) {
        s_out.left = 0;
        s_out.right = 0;
        return;
    }

    /* 角度环目标来自速度环输出；在角度环这里赋值，
     * 让 PID 可视化看到的是「这一拍真正在用的目标」。 */
    s_angle_pid.Target = s_out.speed_out;
    s_angle_pid.Actual = pitch_deg;
    Pid_Update(&s_angle_pid);
    s_angle_ms = HAL_GetTick();

    /* 参考程序写的是 AvePWM = -AnglePID.Out，因为他的俯仰角
     * (AngleAcc = -atan2(AX,AZ)) 与本站约定相反。本工程实测标定为
     * 「前倾 = pitch 正、负占空比 = 前进」，角度环直接取 Out 即可，
     * 不能再取反，否则车会朝倾倒方向加速。
     * 硬件差异调整，非逻辑差异。 */
    float ave = s_angle_pid.Out;

    /* 本车负占空比=前进。Dif>0 要右转，就应让左轮占空比更负、右轮更正。
     * 此符号也保证 TurnPID 的 (speed_l-speed_r) 闭环为负反馈。
     * 参考车的电机符号不同，不能照搬 Left=Ave+Dif/2。 */
    /* 2026-11-20 架构修正（参考掘金《循迹位置环 PID》）：
     * 循迹环不再直接叠加占空比差速，而是给出「左右轮目标速差」，
     * 由 20Hz 的 TurnPID 闭环去执行。
     * 原因：本车 55% 静摩擦门槛下，直接叠加占空比差速会出现
     * 「一轮还在转、另一轮掉到门槛以下停住」的单轮驱动状态，
     * 表现为车头猛烈偏转。交给速度差闭环后，掉速的一侧会被自动补偿。 */
    float dif = s_line_turn_mode == BAL_LINE_TURN_PIVOT ? s_line_steer : s_out.turn_out;
    /* Apply the current cap even between turn-loop updates. */
    float limit = turn_limit(ave);
    dif = clampf(dif, -limit, limit);
    if (s_line_turn_mode == BAL_LINE_TURN_PIVOT || s_line_turn_mode == BAL_LINE_TURN_DEFAULT) {
        s_out.turn_out = dif;
    }

    /* 2026-11-28 符号对照实验已结束：混控恢复成 ave ∓ dif/2。
     * 实测结论（用户现场）：取反前后"只开平衡"的现象完全一样 —— 左轮仍然
     * 更快，说明这一状态下 dif 恒为 0（见 SpeedStep 的空载分支），
     * 混控符号与两轮不对称【无关】。 */
    s_out.left = (int16_t)clampf(ave - dif * 0.5f,
                                 -g_params.motor_duty_max, g_params.motor_duty_max);
    s_out.right = (int16_t)clampf(ave + dif * 0.5f,
                                  -g_params.motor_duty_max, g_params.motor_duty_max);
}

/* ------------------------------------------------------------------
 * 速度环（20Hz）：对应江协 Count1>=50 的那一段
 * ------------------------------------------------------------------ */
void Balance_SpeedStep(float speed_l, float speed_r)
{
    balance_sync_params();

    /* 与江协一致：没在运行时完全不碰 PID。 */
    if (s_enabled == 0U) {
        s_out.speed_out = 0.0f;
        s_out.turn_out = 0.0f;
        return;
    }

    /* 速度目标：短时测试优先，其次是循迹速度，最后是 TSPEED。 */
    /* 不循迹（line_mode=0）时目标速度必须为 0。
     * 原来的 else 分支用 g_params.target_speed（TSPEED 命令设的值），
     * 一旦之前 SET TSPEED 8 并 SAVE 过，地图模式未发车就会一直用 8 当目标，
     * 使能瞬间速度环就把它放大成满舵 —— 实测 MODE 1 使能即冲到 SL=83，
     * 而 MODE 0 因为走 s_line_speed（未发车=0）所以正常。
     * 2026-11-24 修复。 */
    float target_speed = (s_line_mode != 0U) ? s_line_speed : 0.0f;
    if (s_speed_test_active != 0U) {
        if ((int32_t)(HAL_GetTick() - s_speed_test_end) >= 0) {
            s_speed_test_active = 0U;
        } else {
            target_speed = s_speed_test_val;
        }
    }

    /* Use the filtered reading near the target. Each window is normally 50 ms. */
    float ave_raw = (speed_l + speed_r) * 0.5f;
    float dif_raw = speed_l - speed_r;
    if (!s_filt_init) { s_ave_f = ave_raw; s_dif_f = dif_raw; s_filt_init = 1U; }
    /* 2026-11-25 恢复滤波。11-24 排查"使能就冲"时把它关掉了（alpha=1），
     * 之后忘了恢复 —— 后果是速度环直接吃 50ms 窗口的原始编码器速度。
     * 实测（2026-11-25 10:16 日志）：轮速实测均值 4.8、标准差 4.7，
     * 27% 的样本 ≤0（车轮真的在反转），目标倾角在 ±8° 之间反复顶限幅，
     * 车就是"一抖一抖前后震荡着往前蠕动"。
     * 关着滤波时速度环等于在一根 3Hz 的振子上闭环，相位滞后够把
     * 负反馈变成正反馈，所以这一步是必须的。 */
    s_ave_f = (0.7f * s_ave_f) + (0.3f * ave_raw);
    s_dif_f = (0.7f * s_dif_f) + (0.3f * dif_raw);
    float ave_speed = s_ave_f;
    float dif_speed = s_dif_f;
    if (s_creep_i >= 0.0f && s_speed_test_active == 0U) {
        if (ave_raw > target_speed + s_creep_over) {
            /* A newly rolling wheel can outrun the slow speed filter. */
            ave_speed = ave_raw > ave_speed ? ave_raw : ave_speed;
            /* Discard forward drive accumulated before the overspeed.
             * Brake integration must survive repeated overspeed samples. */
            if (s_speed_pid.ErrorInt > 0.0f) s_speed_pid.ErrorInt = 0.0f;
        } else if (target_speed < 0.0f ? ave_raw < target_speed - s_creep_over :
                   (target_speed > 0.0f && ave_raw < -s_creep_over &&
                    ave_raw + s_creep_prev_speed < -s_creep_over)) {
            /* Two signed windows distinguish sustained rollback from a balance pulse. */
            ave_speed = ave_raw < ave_speed ? ave_raw : ave_speed;
            if (s_speed_pid.ErrorInt < 0.0f) s_speed_pid.ErrorInt = 0.0f;
        }
        if (s_creep_brake_kp > 0.0f) {
            s_speed_pid.Kp = s_creep_brake_kp;
            s_speed_pid.Ki = s_creep_brake_ki;
            /* Release the accumulated forward brake once forward motion ends. */
            if (ave_raw <= 0.0f && s_speed_pid.ErrorInt < 0.0f) s_speed_pid.ErrorInt = 0.0f;
        }
        if (s_creep_i == 0.0f) {
            s_speed_pid.Ki = 0.0f;
        } else if (s_speed_pid.Ki > 0.0f) {
            float limit = s_creep_i / s_speed_pid.Ki;
            if (limit < s_speed_pid.ErrorIntMax) {
                s_speed_pid.ErrorIntMax = limit;
                s_speed_pid.ErrorIntMin = -limit;
            }
        }
    }
    s_creep_prev_speed = ave_raw;

    /* 位置环：累计位移（counts -> mm），拉回原点。
     * 只有目标速度为 0（原地保持）时才工作，行驶中不干预循迹。 */
    float cpm = s_line_cpm > 0.0f ? s_line_cpm : g_params.map_cpm;
    if (target_speed == 0.0f) {
        s_pos_mm += cpm > 0.1f ? ave_speed / cpm : 0.0f;
        if (s_pos_mm > 5000.0f) s_pos_mm = 5000.0f;
        if (s_pos_mm < -5000.0f) s_pos_mm = -5000.0f;
    } else {
        s_pos_mm = 0.0f;   /* 一旦要走，位置基准清零 */
    }
    float pos_cmd = 0.0f;
    if ((target_speed == 0.0f) && s_creep_i < 0.0f && (g_params.pos_kp > 0.0f)) {
        pos_cmd = -g_params.pos_kp * s_pos_mm - g_params.pos_kd * ave_speed;
        if (pos_cmd > 4.0f) pos_cmd = 4.0f;
        if (pos_cmd < -4.0f) pos_cmd = -4.0f;
    }

    /* 速度环 → 目标倾角（对应参考的 AnglePID.Target = SpeedPID.Out）。 */
    s_speed_pid.Target = target_speed + pos_cmd;
    s_speed_pid.Actual = ave_speed;
    Pid_Update(&s_speed_pid);
    s_out.speed_out = s_speed_pid.Out;
    s_speed_ms = HAL_GetTick();
    if (s_line_turn_mode == BAL_LINE_TURN_PIVOT) return;

    /* 转向环（差速闭环）：循迹模式使用目标速差，TURN 测试注入差速目标。 */
    float bias = 0.0f;
    if (s_turn_test_active != 0U) {
        if ((int32_t)(HAL_GetTick() - s_turn_test_end) >= 0) {
            s_turn_test_active = 0U;
        } else {
            bias = s_turn_test_val;
        }
    }

    /* 循迹模式下，TurnPID 的目标是「左右轮目标速差」（counts/10ms）；
     * 非循迹模式目标为 0，保持直行。 */
    float steer_target = (s_line_mode != 0U) ? s_line_steer : bias;

    /* ---- 转向环反馈：编码器差速 与 陀螺等效差速 融合（T_GYR）----
     * 为什么需要陀螺：编码器差速的量化是 1 个计数，1 计数/10ms 折算成地面
     * 差速 29mm/s、再折算成偏航角速度是 **8.6°/s**。而缓弯（R≈1200mm、
     * 车速 176mm/s）只需要 8.3°/s —— **比转向环的反馈分辨率还小**，
     * 换句话说：缓弯要求的那点差速，这个环路根本分辨不出来，只能靠噪声乱撞。
     * 急弯（R≈290mm）需要 34.8°/s，是分辨率的 4 倍，所以 L04 反而转得很好 ——
     * 这正好对上实车现象。
     * 陀螺的分辨率是 0.1°/s 量级，用它当反馈，缓弯才谈得上"控得住"。
     * 折算：ω[rad/s] × 轮距[mm] = 地面速差[mm/s] → ×cpm/100 = 计数/10ms；
     * 符号：ω>0 逆时针 = 左转 = 右轮更快 = (speed_l - speed_r) < 0，所以取负。 */
    float dif_meas = dif_speed;

    if (s_line_turn_mode != BAL_LINE_TURN_REENTRY && g_params.turn_gyro > 0.001f) {
        float k = (g_params.turn_gyro > 1.0f) ? 1.0f : g_params.turn_gyro;
        float track = s_line_track_mm > 0.0f ? s_line_track_mm : g_params.map_track_mm;
        float dif_yaw = -s_yaw_dps * 0.0174533f * track * (cpm > 0.1f ? cpm : 3.41f) * 0.01f;

        dif_meas = ((1.0f - k) * dif_speed) + (k * dif_yaw);
    }

    /* 空载判定：目标速差≈0 的累计时间。
     * 为什么需要它（2026-11-24 实测）：
     *   转向环的输出是叠加到两轮上的「反对称占空比差」，但它的反馈量
     *   Actual = speed_l - speed_r 只有 1~3 个编码器计数的量化噪声。
     *   Kp=2.5 会把这个噪声放大成 ±5~7 计数的差速指令（约 ±6~8% 占空比），
     *   两轮一正一反地抖动 —— 这就是地图/混合模式「只开平衡整车抽动」的来源。
     *   同一台车 MODE 0（未 LINE ON，转向环完全停手）就不抽，差别只在这里。
     * 处理：没有转向需求就复位并锁 0（等价于 MODE 0 的行为）；
     *   一旦出现过弯需求（|target| >= EPS）立刻恢复闭环，没有延迟。 */
    if ((s_line_mode != 0U) && (s_turn_test_active == 0U) &&
        (steer_target < TURN_IDLE_EPS) && (steer_target > -TURN_IDLE_EPS)) {
        uint16_t step = (uint16_t)(g_params.control_period_ms * SPEED_LOOP_DIVIDER);
        if (s_turn_idle_ms < 60000U) {
            s_turn_idle_ms = (uint16_t)((s_turn_idle_ms > (60000U - step))
                                        ? 60000U : (s_turn_idle_ms + step));
        }
    } else {
        s_turn_idle_ms = 0U;
    }

    s_turn_pid.Target = steer_target;
    /* 不循迹（未发车 / MODE 0 且未使能循迹）或转向环空载时，转向环必须完全停手：
     * 平衡过程中左右轮速差本来就在 ±几个计数抖动，Kp=2.5 会把它放大成
     * 顶限幅的差速，车就原地抽。2026-11-24 实测 TUR 顶 ±20、目标却是 0。
     * （2026-11-28 曾在空载时加过"双轮均衡"分支，用户要求删掉，已还原。） */
    if (((s_line_mode == 0U) && (s_turn_test_active == 0U)) ||
        (s_turn_idle_ms >= TURN_IDLE_MS)) {
        Pid_Reset(&s_turn_pid);
        s_turn_pid.Actual = dif_meas;
        s_out.turn_out = 0.0f;
    } else {
        /* 循迹时目标速差回到 0（车已回正）就清掉转向积分。
         * 否则积分会记住刚才"一直差一点"的累积量，车回正后仍然保留差速输出，
         * 表现为回到中心线还要往原方向偏一点。 */
        if (s_line_mode != 0U && s_line_steer == 0.0f) {
            s_turn_pid.ErrorInt = 0.0f;
        }
        s_turn_pid.Actual = dif_meas;
        Pid_Update(&s_turn_pid);
        /* 只在闭环分支写输出：原来的无条件赋值会把上面强行锁的 0 又盖掉，
         * 靠 Pid_Reset 恰好把 Out 清成 0 才没出问题，属于隐患。 */
        s_out.turn_out = s_turn_pid.Out;
    }
}

const BalanceOutput *Balance_Get(void)
{
    return &s_out;
}

/* PID 可视化接口：返回三个环「本拍实际使用的」目标 / 实际值。
 * 未使能时 valid = 0，PC 端据此提示"当前固件没有 PID 反馈数据"。 */
BalancePidStatus Balance_GetPidStatus(void)
{
    BalancePidStatus status = {0};
    if (s_enabled == 0U) {
        return status;
    }
    status.angle = (BalancePidReading){s_angle_pid.Target, s_angle_pid.Actual};
    status.speed = (BalancePidReading){s_speed_pid.Target, s_speed_pid.Actual};
    status.turn = (BalancePidReading){s_turn_pid.Target, s_turn_pid.Actual};
    status.angle_ms = s_angle_ms;
    status.speed_ms = s_speed_ms;
    status.valid = (uint8_t)(s_angle_pid.primed |
                             (s_speed_pid.primed << 1U) |
                             (s_turn_pid.primed << 2U));
    return status;
}
