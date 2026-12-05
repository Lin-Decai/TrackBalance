/* Actual production modules + synthetic sensor values. No hardware connection. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "pid.h"
#include "param.h"
#include "balance.h"
#include "photoelectric.h"
#include "line_track.h"
#include "map_track.h"
#include "segmented_track.h"
#include "telemetry_format.h"

/* map_track.c 里那段临时 RV 诊断会调 Comm_SendText；主机测试不链接 comm.c，
 * 这里给个空实现（签名与 App/communication/comm.h 一致）。 */
void Comm_SendText(const char *text)
{
    (void)text;
}


HostGpio g_host_gpio_b;
static uint32_t now_ms;
uint32_t HAL_GetTick(void) { return now_ms; }

static void nearf(float actual, float expected)
{
    if (fabsf(actual - expected) >= 0.001f) {
        fprintf(stderr, "nearf FAIL: actual=%.4f expected=%.4f", (double)actual, (double)expected);
        putc(10, stderr);
    }
    assert(fabsf(actual - expected) < 0.001f);
}

static void test_compensation(void)
{
    Pid p = {0};
    Pid_Init(&p);
    p.Kp = 1.0f;
    p.OutOffset = 43.0f;
    p.OutMin = -100.0f;
    p.OutMax = 100.0f;
    p.Target = 0.01f;
    Pid_Update(&p);
    nearf(p.Out, 43.01f);  /* Legacy mode is unchanged. */
    p.Target = -0.01f;
    Pid_Update(&p);
    nearf(p.Out, -43.01f);

    p.OutSoftZone = 5.0f;
    p.Target = 0.01f;
    Pid_Update(&p);
    nearf(p.Out, 0.096f);
    p.Target = -0.01f;
    Pid_Update(&p);
    nearf(p.Out, -0.096f); /* Small crossings do not cause an 86% jump. */
    p.Target = 0.0f;
    Pid_Update(&p);
    nearf(p.Out, 0.0f);
    p.Target = 5.0f;
    Pid_Update(&p);
    nearf(p.Out, 48.0f);   /* Full compensation at the boundary. */
    p.Target = 90.0f;
    Pid_Update(&p);
    nearf(p.OutRaw, 90.0f);
    nearf(p.Out, 100.0f);
    p.Target = -90.0f;
    Pid_Update(&p);
    nearf(p.Out, -100.0f);

    p.Kp = 0.0f;
    p.Kd = 9.0f;
    p.OutOffset = 0.0f;
    Pid_Reset(&p);
    p.Actual = 2.0f;
    Pid_Update(&p);
    nearf(p.Out, 0.0f);
    p.Target = 10.0f;
    Pid_Update(&p);
    nearf(p.Out, 0.0f);    /* Target step must not kick the measurement D term. */
    p.Actual = 3.0f;
    Pid_Update(&p);
    nearf(p.Out, -9.0f);
    puts("PASS: compensation crossings, legacy mode, saturation, measurement D");
}

static void test_drive_signs(void)
{
    Param_Init();
    g_params.angle_out_offset = 0.0f;
    g_params.angle_kd = 0.0f;
    g_params.turn_kp = 1.0f;
    g_params.turn_ki = 0.0f;
    Balance_Init();
    Balance_AngleStep(10.0f);
    assert(Balance_Get()->left == 0 && Balance_Get()->right == 0);
    Balance_Enable();
    Balance_AngleStep(10.0f);
    assert(Balance_Get()->left < 0 && Balance_Get()->right < 0);

    /* 这一段验证的是「平均 ± 差速/2」的合成算术，不是差速限幅，
     * 所以把 T_MAX 放大到能容纳 20（默认值已改成 12，见 param.c）。 */
    g_params.turn_out_max = 50.0f;
    Balance_SetLineMode(1U);
    Balance_SetLineSteer(20.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    Balance_AngleStep(10.0f);
    /* 混控已于 2026-11-28 改回 ave ∓ dif/2（符号对照实验结束），期望值同步还原。 */
    assert(Balance_Get()->left == -40 && Balance_Get()->right == -20);
    Balance_SetLineSteer(-20.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    Balance_AngleStep(10.0f);
    assert(Balance_Get()->left == -20 && Balance_Get()->right == -40);

    Balance_SetLineMode(0U);
    g_params.speed_kp = 0.0f;
    g_params.speed_ki = 0.0f;
    g_params.turn_kp = 1.0f;
    Balance_SpeedStep(4.0f, 0.0f);
    Balance_AngleStep(10.0f);
    /* 2026-11-24 行为变更：不循迹（LineMode=0）时转向环必须完全停手。
     * 原因：平衡过程左右轮速差本来就在 ±几个计数抖动，Kp=1.0 会把它放大成
     * 顶限幅的差速，实测 TUR 顶 ±20、目标却是 0，车原地抽。 */
    assert(Balance_Get()->turn_out == 0.0f);
    Balance_Disable();
    Balance_AngleStep(10.0f);
    assert(Balance_Get()->left == 0 && Balance_Get()->right == 0);

    Balance_Enable();
    g_params.speed_kp = 1.0f;
    /* 2026-11-24 行为变更：TSPEED（g_params.target_speed）不再参与速度环目标，
     * 目标速度只来自循迹层的 s_line_speed。否则 Flash 里存过一次
     * SET TSPEED 8 之后，地图模式「只开平衡」就会拿 8 当目标冲出去。
     * 这里先把这条锁住：不循迹时给多大的 TSPEED，速度环都不许出力。 */
    g_params.target_speed = 10.0f;
    Balance_SpeedStep(0.0f, 0.0f);
    assert(Balance_Get()->speed_out == 0.0f);
    /* 要验证速度环出力，必须真的打开循迹并给目标速度。 */
    Balance_SetLineMode(1U);
    Balance_SetLineSpeed(10.0f);
    Balance_SetLineSteer(0.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    assert(Balance_Get()->speed_out > 0.0f);
    /* 循迹模式下转向环执行的是目标速差 */
    Balance_SetLineSteer(20.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    assert(Balance_Get()->turn_out > 0.0f);
    /* 台架 TURN 测试只在「不循迹」时生效：循迹时目标速差接管，
     * 注入的 bias 会被忽略（否则过弯时会和循迹指令打架）。 */
    Balance_SetLineMode(0U);
    Balance_StartTurnTest(20.0f, 1000U, 0.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    assert(Balance_Get()->turn_out > 0.0f);
    Balance_Disable();
    Balance_Enable();
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->left == 0 && Balance_Get()->right == 0);

    g_params.turn_ki = 0.3f;
    Balance_SetLineMode(1U);
    Balance_SetLineSteer(12.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    assert(Balance_Get()->turn_out > 0.0f);
    Balance_SetLineSteer(0.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->turn_out, 0.0f);

    /* 2026-11-24：转向环空载锁 0。
     * 目标速差长期为 0 时，转向环的反馈量只有编码器 1~3 计数的量化噪声，
     * Kp 会把它放大成左右反对称的差速指令 —— 这就是"地图/混合模式只开平衡
     * 整车抽动、光电模式不抽"的差别。累计够 TURN_IDLE_MS 后必须严格锁 0。 */
    g_params.turn_ki = 0.3f;
    Balance_SetLineMode(1U);
    Balance_SetLineSteer(0.0f);
    /* 左右轮速差持续 3 计数（纯噪声），转向积分会被喂大 */
    for (unsigned i = 0; i < 12U; ++i) {
        Balance_SpeedStep(5.0f, 2.0f);
    }
    assert(Balance_Get()->turn_out == 0.0f);
    /* 一旦出现真实转向需求，立刻恢复闭环，不等计时 */
    Balance_SetLineSteer(12.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    assert(Balance_Get()->turn_out > 0.0f);
    puts("PASS: drive signs, turn feedback, clean re-enable state");
}

static uint8_t reverse5(uint8_t m)
{
    uint8_t r = 0U;
    for (unsigned i = 0; i < 5U; ++i) {
        if (m & (1U << i)) r |= (uint8_t)(1U << (4U - i));
    }
    return r;
}

static void feed_photo(uint8_t physical_mask, uint32_t duration_ms)
{
    uint8_t electrical = reverse5(physical_mask); /* Current 180-degree installation. */
    g_host_gpio_b.IDR = ((uint32_t)(~electrical & 0x1FU)) << 11U;
    for (uint32_t i = 0; i < duration_ms; i += 2U) {
        now_ms += 2U;
        Photo_Update(now_ms);
        if (now_ms % 10U == 0U) Line_Step(Photo_Get(), now_ms);
    }
}

static void test_photo_and_route(void)
{
    Photo_Init();
    Line_Init();
    /* Cover every possible five-bit pattern, not only singleton sensors. */
    for (uint8_t m = 0U; m < 32U; ++m) {
        feed_photo(m, 10U);
        const PhotoState *p = Photo_Get();
        assert(p->mask == m);
    }
    feed_photo(1U, 10U);
    assert(Photo_Get()->pos == -100);
    feed_photo(16U, 10U);
    assert(Photo_Get()->pos == 100);

    Line_Start(now_ms);
    feed_photo(4U, 220U);
    feed_photo(1U, 60U);
    assert(Line_Get()->state == TRACK_ST_NORMAL);
    assert(Line_Get()->steer < 0.0f);
    feed_photo(0U, 300U);
    assert(Line_Get()->state == TRACK_ST_LOST);
    feed_photo(4U, 40U);
    assert(Line_Get()->state == TRACK_ST_NORMAL);
    feed_photo(4U, 400U);
    assert(Line_GetRunState() == TRACK_RUN_ON);
    Line_Stop(now_ms);
    feed_photo(4U, 520U);
    assert(Line_IsEnabled() == 0U);
    nearf(Line_Get()->speed, 0.0f);
    puts("PASS: all photo masks, line tracking and loss recovery, start/stop ramps");
}

static void test_line_derivative(void)
{
    PhotoState photo = {0};
    Line_Init();
    LineParams *params = Line_GetParams();
    params->kp = 0.0f;
    params->kd = 1.0f;
    params->kd_yaw = 0.0f;   /* 隔离陀螺项，只验证位置微分 */
    params->pos_alpha = 0.5f;
    params->d_alpha = 1.0f;
    /* 本工程死区是把「偏差」置零（与参考 TAOtao main.c 一致），
     * D 项也用置零后的偏差，所以这里必须关掉死区才能量到微分响应。 */
    params->pos_dead = 0;
    params->steer_ramp = 50.0f;
    params->start_ramp_ms = 0U;

    photo.mask = 0x04U;
    photo.active = 1U;
    photo.pos = 1;
    Line_Start(now_ms);
    for (uint32_t i = 1U; i <= 4U; ++i) {
        Line_Step(&photo, now_ms + i * 10U);
    }
    nearf(Line_Get()->steer, 0.0625f);
    puts("PASS: line derivative uses the unquantized filtered position");
}

static void test_line_gap_timeout(void)
{
    PhotoState photo = {0};
    uint32_t t = now_ms;

    Line_Init();
    Line_GetParams()->start_ramp_ms = 0U;
    Line_Start(t);

    photo.mask = 0x04U;
    photo.active = 1U;
    Line_Step(&photo, t += 10U);

    photo.mask = 0U;
    photo.active = 0U;
    photo.lost = 1U;
    for (uint32_t i = 0U; i < 11U; ++i) {
        Line_Step(&photo, t += 10U);
    }
    assert(Line_Get()->state == TRACK_ST_NORMAL);
    assert(Line_Get()->gap == 1U);

    Line_Step(&photo, t += 10U);
    assert(Line_Get()->state == TRACK_ST_LOST);
    assert(Line_Get()->gap == 0U);
    assert(Line_Get()->lost_ms >= Line_GetParams()->lost_ms);
    now_ms = t;
    puts("PASS: inner-sensor gaps are tolerated briefly, then enter search");
}

static void test_line_sharp_corner_classification(void)
{
    const uint8_t masks[] = {0x07U, 0x0FU};
    PhotoState photo = {0};

    for (uint32_t i = 0U; i < 2U; ++i) {
        uint32_t t = now_ms;
        Line_Init();
        LineParams *params = Line_GetParams();
        params->element_table = 0U;
        params->lost_ms = 10U;
        params->search_timeout_ms = 1000U;
        params->flip_sharp_deg = 100.0f;
        params->flip_gentle_deg = 20.0f;
        params->start_ramp_ms = 0U;
        params->steer_ramp = 50.0f;
        Line_Start(t);

        photo.mask = masks[i];
        photo.active = (i == 0U) ? 3U : 4U;
        photo.pos = -50;
        photo.lost = 0U;
        Line_Step(&photo, t += 10U);

        photo.mask = 0U;
        photo.active = 0U;
        photo.lost = 1U;
        Line_Step(&photo, t += 10U);
        for (uint32_t j = 0U; j < 50U; ++j) {
            Line_SetYawRate(50.0f);
            Line_Step(&photo, t += 10U);
        }

        if (i == 0U) {
            assert(Line_Get()->steer < 0.0f);
        } else {
            assert(Line_Get()->steer > 0.0f);
        }
        now_ms = t;
    }
    puts("PASS: sharp turns and wide masks use the correct search threshold");
}

static void element_frame(uint32_t *t, uint8_t mask, int16_t counts, float yaw)
{
    PhotoState photo = {.mask = mask, .lost = (mask == 0U)};
    int sum = 0;
    for (uint8_t i = 0U; i < 5U; ++i) {
        if ((mask & (1U << i)) != 0U) {
            ++photo.active;
            sum += (int)i - 2;
        }
    }
    if (photo.active != 0U) {
        photo.pos = (int16_t)(sum * 50 / photo.active);
    }
    Line_SetChassis(counts, counts);
    Line_SetYawRate(yaw);
    *t += 10U;
    Line_Step(&photo, *t);
}

static void test_line_contextual_elements(void)
{
    static const uint8_t corners[] = {0x03U, 0x07U, 0x0FU, 0x18U, 0x1CU, 0x1EU};
    uint32_t t = 100U;
    for (unsigned i = 0U; i < sizeof(corners); ++i) {
        Line_Init();
        LineParams *p = Line_GetParams();
        assert(p->corner90.back_brake_ms == 750U && p->element_turn90_min == 90U);
        nearf(p->corner90.inner, 0.2f);
        nearf(p->corner90.turn_speed, 20.0f);
        p->corner90.turn_speed = 6.5f;
        p->start_ramp_ms = 0U;
        p->element_search_turn_duty = 19.0f;
        p->corner90.hold_ms = 10U;
        p->corner90.ramp = 0.0f;
        p->element_back_margin = 0U;
        p->corner90.back_slow_counts = 15U;
        p->corner90.back_creep = 2.5f;
        p->element_turn90 = 10.125f;
        p->element_turn90_min = 8U;
        p->corner90.pivot_kp = 1.0f;
        p->corner90.inner = 2.0f;
        Line_Start(t);
        element_frame(&t, 0x04U, 0, 0.0f);
        element_frame(&t, corners[i], 10, 0.0f);
        assert(Line_Get()->element == LINE_E_CORNER && Line_Get()->steer == 0.0f);
        nearf(Line_Get()->speed, p->element_speed);
        element_frame(&t, 0U, 10, 0.0f);
        assert(Line_Get()->element == LINE_E_BRAKE && Line_Get()->speed == 0.0f);
        element_frame(&t, 0U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_BACK);
        nearf(Line_Get()->turn_duty, 0.0f);
        nearf(Line_Get()->speed, -p->corner90.back_speed);
        element_frame(&t, corners[i], -10, 0.0f);
        assert(Line_Get()->element == LINE_E_BACK);
        nearf(Line_Get()->speed, -p->corner90.back_creep);
        element_frame(&t, (i < 3U) ? 0x06U : 0x08U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_BRAKE);
        for (unsigned tick = 0U; tick < 74U; ++tick) {
            element_frame(&t, 0x04U, -3, 0.0f);
            assert(Line_Get()->element == LINE_E_BRAKE);
            nearf(Line_Get()->speed, 0.0f);
        }
        element_frame(&t, 0x04U, -3, 0.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        nearf(Line_Get()->turn_duty, p->corner90.turn_duty);
        float turn = Line_Get()->steer;
        assert((i < 3U) ? (turn < 0.0f) : (turn > 0.0f));
        nearf(Line_Get()->speed - fabsf(turn) * 0.5f, 2.0f);
        element_frame(&t, corners[i], 0, 0.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        element_frame(&t, 0x04U, 0, (i < 3U) ? 775.0f : -775.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        assert(fabsf(Line_Get()->steer) < fabsf(turn));
        assert(Line_Get()->speed - fabsf(Line_Get()->steer) * 0.5f > 0.0f);
        element_frame(&t, 0x06U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        if (i == 3U) {
            p->corner90.turn_ms = 30U;
            element_frame(&t, 0U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_TURN);
            element_frame(&t, 0U, 0, -100.0f);
            assert(Line_Get()->state == TRACK_ST_LOST);
        } else {
            element_frame(&t, 0x06U, 0, (i < 3U) ? 100.0f : -100.0f);
            assert(Line_Get()->state == TRACK_ST_NORMAL);
        }
        assert(Line_Get()->element == LINE_E_NORMAL);
        if (i != 3U) {
            element_frame(&t, corners[i], 0, 0.0f);
            assert(Line_Get()->element == LINE_E_NORMAL);
            element_frame(&t, 0x04U, 0, 0.0f);
            element_frame(&t, corners[i], 0, 0.0f);
            assert(Line_Get()->element == LINE_E_NORMAL);
            for (unsigned tick = 0U; tick < 50U; ++tick) {
                element_frame(&t, 0x04U, 0, 0.0f);
            }
            element_frame(&t, corners[i], 0, 0.0f);
            assert(Line_Get()->element == LINE_E_CORNER);
        }
    }

    Line_Init();
    LineParams *p = Line_GetParams();
    p->start_ramp_ms = 0U;
    p->corner90.hold_ms = 20U;
    p->element_ms = 60U;
    p->element_offset_hold_ms = 20U;
    p->element_ring_ms = 60U;
    p->element_cross_ms = 60U;
    p->element_ring_hold_ms = 20U;
    p->element_cross_hold_ms = 20U;
    p->element_angle = 60.0f;
    p->corner90.brake_ms = 50U;
    Line_Start(t);
    element_frame(&t, 0x03U, 8, 0.0f);
    element_frame(&t, 0U, 8, 0.0f);
    for (uint32_t tick = 0U; tick < 4U; ++tick) {
        element_frame(&t, 0U, 2, 0.0f);
        assert(Line_Get()->element == LINE_E_BRAKE);
    }
    for (uint32_t tick = 0U; tick < 8U; ++tick) {
        Line_SetChassis(4, -4);
        const PhotoState white = {.lost = 1U};
        Line_Step(&white, t += 10U);
        assert(Line_Get()->element == LINE_E_BRAKE);
        assert(Line_Get()->element_first == 0x03U);
        nearf(Line_Get()->speed, 0.0f);
    }
    element_frame(&t, 0U, 3, 0.0f);
    assert(Line_Get()->element == LINE_E_BRAKE);
    element_frame(&t, 0U, 3, 0.0f);
    assert(Line_Get()->element == LINE_E_BACK);
    assert(Line_Get()->speed < 0.0f);

    p->corner90.brake_ms = 800U;
    Line_Start(t);
    p->element_table = 0U;
    element_frame(&t, 0x05U, 0, 0.0f);
    assert(Line_Get()->ring != 0U && Line_Get()->element == LINE_E_NORMAL);
    p->element_table = 1U;
    Line_Start(t);
    element_frame(&t, 0x07U, 0, 0.0f);
    element_frame(&t, 0x0CU, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_CORNER);
    element_frame(&t, 0x10U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_CROSS);
    assert(Line_Get()->element_seen == 0x1FU);

    Line_Start(t);
    element_frame(&t, 0x05U, 0, 0.0f);
    element_frame(&t, 0x0FU, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_CORNER && Line_Get()->element_first == 0x05U);
    element_frame(&t, 0x10U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_CROSS && Line_Get()->ring == 0U);

    Line_Start(t);
    element_frame(&t, 0x05U, 0, 0.0f);
    element_frame(&t, 0x07U, 0, 0.0f);
    element_frame(&t, 0x07U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_CORNER);
    element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_BRAKE && Line_Get()->ring == 0U);

    Line_Start(t);
    element_frame(&t, 0x05U, 0, 0.0f);
    element_frame(&t, 0x0DU, 0, 0.0f);
    for (unsigned i = 0U; i < 5U; ++i) element_frame(&t, 0x06U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_NORMAL && Line_Get()->ring == 0U);

    Line_Start(t);
    element_frame(&t, 0x1FU, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_CROSS);
    nearf(Line_Get()->speed, p->element_cross_straight);
    nearf(Line_Get()->steer, 0.0f);

    Line_Start(t);
    element_frame(&t, 0x05U, 0, 0.0f);
    for (unsigned i = 0; i < 5U; ++i) element_frame(&t, 0x06U, 0, 0.0f);
    assert(Line_Get()->ring == 0U);
    element_frame(&t, 0x04U, 0, 0.0f);
    assert(Line_Get()->ring != 0U);
    element_frame(&t, 0x07U, 0, 0.0f);
    assert(Line_Get()->ring != 0U && Line_Get()->element == LINE_E_NORMAL);

    Line_Start(t);
    element_frame(&t, 0x02U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_OFFSET);
    element_frame(&t, 0x04U, 0, 0.0f);
    element_frame(&t, 0x04U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_NORMAL);
    element_frame(&t, 0x01U, 1, 0.0f);
    element_frame(&t, 0U, 1, 0.0f);
    assert(Line_Get()->element == LINE_E_SEARCH && Line_Get()->steer < 0.0f);
    element_frame(&t, 0x02U, 1, 20.0f);
    assert(Line_Get()->element == LINE_E_NORMAL);
    element_frame(&t, 0x10U, 1, 0.0f);
    element_frame(&t, 0U, 1, 0.0f);
    for (unsigned i = 0; i < 59U; ++i) element_frame(&t, 0U, 1, -100.0f);
    assert(Line_Get()->element == LINE_E_SEARCH);
    element_frame(&t, 0U, 1, -100.0f);
    assert(Line_Get()->element == LINE_E_BRAKE);
    p->corner120.back_counts = 10U;
    p->corner120.hold_ms = 20U;
    p->corner120.back_brake_ms = 0U;
    for (unsigned i = 0; i < 2U; ++i) element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_BACK && Line_Get()->steer < 0.0f);
    element_frame(&t, 0U, -10, 0.0f);
    assert(Line_Get()->element == LINE_E_BRAKE);
    element_frame(&t, 0x04U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_NORMAL);
    assert(Line_Get()->state == TRACK_ST_NORMAL);
    assert(Line_Get()->speed > 0.0f);
    Line_SetChassis(0, 0);
    Line_SetYawRate(0.0f);
    puts("PASS: contextual masks, 90-degree fast path, 120-degree search and reversing");
}

static void test_line_corner_pair_outer_loss(void)
{
    uint32_t t = 100U;
    for (unsigned i = 0U; i < 4U; ++i) {
        uint8_t pair = (i & 1U) != 0U ? 0x18U : 0x03U;
        uint8_t outer = (i & 1U) != 0U ? 0x10U : 0x01U;
        float direction = (i & 1U) != 0U ? 1.0f : -1.0f;
        Line_Init();
        LineParams *p = Line_GetParams();
        p->start_ramp_ms = 0U;
        p->corner120.hold_ms = 10U;
        p->corner120.ramp = 0.0f;
        p->element_angle = 50.0f;
        if (i == 1U) p->element_ms = 30U;   /* Window expires on the blank frame. */
        if (i == 2U) p->element_ms = 20U;   /* Window expires while still on the edge. */
        if (i == 3U) p->element_counts = 1U;

        Line_Start(t);
        element_frame(&t, 0x04U, 0, 0.0f);
        element_frame(&t, pair, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_CORNER);
        element_frame(&t, outer, 1, 0.0f);
        assert(Line_Get()->element != LINE_E_BRAKE);
        element_frame(&t, outer, 0, 0.0f);
        assert(Line_Get()->element != LINE_E_BRAKE);
        element_frame(&t, 0U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_SEARCH && Line_Get()->element_first == outer);
        assert(Line_Get()->state == TRACK_ST_LOST && direction * Line_Get()->steer > 0.0f);
        element_frame(&t, 0U, 0, -direction * 4800.0f);
        assert(Line_Get()->element == LINE_E_SEARCH);
        if ((i & 1U) != 0U) {
            element_frame(&t, 0x04U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_NORMAL && Line_Get()->state == TRACK_ST_NORMAL);
        } else {
            element_frame(&t, 0U, 0, -direction * 300.0f);
            assert(Line_Get()->element == LINE_E_BRAKE);
            element_frame(&t, 0U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_BACK);
            nearf(Line_Get()->speed, -0.5f * (p->corner120.back_speed + p->corner120_back_inner));
        }
    }
    puts("PASS: corner-pair then outer spot and blank uses lost-line recovery in both directions");
}

static void test_line_element_parameter_isolation(void)
{
    uint32_t t = 100U;
    Line_Init();
    LineParams *p = Line_GetParams();
    nearf(p->speed_base, 5.0f);
    nearf(p->speed_straight, 4.0f);
    nearf(p->element_cross_straight, 6.0f);
    nearf(p->element_ring_exit_speed, 6.0f);
    nearf(g_params.ring_speed, 6.0f);
    nearf(p->corner90.back_speed, 7.0f);
    nearf(p->corner90.back_creep, 3.0f);
    nearf(p->corner120.back_speed, 11.0f);
    nearf(p->corner120.back_creep, 3.5f);
    nearf(p->corner120.turn_speed, 4.5f);
    nearf(p->corner120.inner, 2.0f);
    nearf(p->element_angle, 20.0f);
    nearf(p->corner120_back_angle, 70.0f);
    nearf(p->element_turn120, 50.0f);
    nearf(p->corner120_back_inner, 0.2f);
    nearf(p->corner120_straight_back_speed, 3.0f);
    assert(p->corner120_straight_back_counts == 150U && p->corner120_straight_back_ms == 3000U);
    nearf(p->corner120_forward_speed, 3.25f);
    nearf(p->corner120_forward_steer, 2.5f);
    nearf(p->corner120_center_min_angle, 25.0f);
    nearf(p->element_search_turn_duty, 30.0f);
    assert(p->corner120.back_brake_ms == 500U);

    p->start_ramp_ms = 0U;
    p->speed_base = p->speed_straight = 1.0f;
    p->steer_max = 1.0f;
    p->corner90.hold_ms = 1000U;
    p->corner90.back_speed = p->corner90.back_creep = 0.5f;
    p->corner90.back_brake_ms = 5000U;
    p->corner90.turn_speed = 1.0f;
    p->corner90.turn_duty = 1.0f;
    p->corner120.steer_ramp = p->corner120.ramp = 0.0f;
    p->corner120.turn_duty = 22.0f;
    p->corner120_back_duty = 21.0f;
    p->corner120.back_speed = 4.0f;
    p->corner120_back_angle = 50.0f;
    p->element_search_turn_duty = 19.0f;
    p->corner120.back_counts = 45U;
    p->corner120.back_slow_counts = 15U;
    p->corner120_straight_back_counts = 10U;
    p->element_ms = 10U;
    p->element_speed = 1.0f;
    p->element_ring_ramp = 0.0f;
    p->element_ring_ms = 60U;
    p->element_ring_counts = 500U;

    Line_Start(t);
    element_frame(&t, 0x04U, 0, 0.0f);
    nearf(Line_Get()->speed, 1.0f);
    nearf(Line_Get()->turn_duty, 0.0f);
    element_frame(&t, 0x1FU, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_CROSS);
    nearf(Line_Get()->speed, 6.0f);

    Line_Start(t);
    element_frame(&t, 0x05U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_RING);
    nearf(Line_Get()->speed, p->element_ring_slow);
    for (unsigned i = 0U; i < 5U; ++i) {
        element_frame(&t, 0x06U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_RING);
    }
    element_frame(&t, 0x04U, 0, 0.0f);
    assert(Line_Get()->ring != 0U);

    Line_Start(t);
    element_frame(&t, 0x04U, 0, 0.0f);
    element_frame(&t, 0x01U, 60, 0.0f);
    element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_SEARCH);
    nearf(Line_Get()->speed, p->element_search_speed);
    nearf(Line_Get()->turn_duty, 19.0f);
    assert(Line_Get()->steer < -p->steer_max);
    element_frame(&t, 0U, 0, 5100.0f);
    assert(Line_Get()->element == LINE_E_BRAKE);
    for (unsigned i = 0U; i < 3U; ++i) element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_BACK);
    nearf(Line_Get()->speed, -2.1f);
    nearf(Line_Get()->turn_duty, 21.0f);
    element_frame(&t, 0x04U, -15, 0.0f);
    nearf(Line_Get()->speed, -2.1f);
    element_frame(&t, 0x04U, -15, 0.0f);
    nearf(Line_Get()->speed, -1.85f);
    element_frame(&t, 0x04U, -10, -5100.0f);
    assert(Line_Get()->element == LINE_E_BACK_STRAIGHT);
    nearf(Line_Get()->speed, -p->corner120_straight_back_speed);
    nearf(Line_Get()->steer, 0.0f);
    element_frame(&t, 0x04U, -10, 0.0f);
    assert(Line_Get()->element == LINE_E_BRAKE);
    for (unsigned i = 0U; i < 49U; ++i) element_frame(&t, 0x04U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_BRAKE);
    element_frame(&t, 0x04U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_TURN);
    assert(Line_Get()->steer < 0.0f);
    nearf(Line_Get()->speed + fabsf(Line_Get()->steer) * 0.5f, 4.5f);
    nearf(Line_Get()->speed - fabsf(Line_Get()->steer) * 0.5f, 2.0f);
    nearf(Line_Get()->turn_duty, 22.0f);
    puts("PASS: 90-degree settings do not affect straight, cross, ring or 120-degree targets");
}

static void test_line_slowdown_uses_elapsed_time(void)
{
    PhotoState photo = {0};
    uint32_t t = now_ms;

    Line_Init();
    LineParams *params = Line_GetParams();
    params->kp = 0.0f;
    params->kd = 0.0f;
    params->kd_yaw = 0.0f;
    params->pos_alpha = 1.0f;
    params->pos_dead = 0;
    params->speed_base = 10.0f;
    params->speed_straight = 10.0f;
    params->start_ramp_ms = 0U;
    Line_Start(t);

    photo.mask = 0x10U;
    photo.active = 1U;
    photo.pos = 100;
    Line_Step(&photo, t += 10U);
    nearf(Line_Get()->speed, 5.5f);

    photo.mask = 0x04U;
    photo.pos = 0;
    Line_Step(&photo, t += 20U);
    nearf(Line_Get()->speed, 6.1f);
    now_ms = t;
    puts("PASS: curve slowdown releases according to elapsed time");
}

static void test_line_ordinary_loss_uses_120_recovery(void)
{
    uint32_t t = 100U;
    Line_Init();
    LineParams *params = Line_GetParams();
    params->lost_ms = 30U;
    params->flip_gentle_deg = 20.0f;
    params->element_search_ms = 100U;
    params->element_angle = 50.0f;
    params->start_ramp_ms = 0U;
    params->corner120.brake_ms = 50U;
    params->corner120.back_ms = 50U;
    params->corner120.back_brake_ms = 0U;
    Line_Start(t);

    element_frame(&t, 0x08U, 0, 0.0f);
    for (unsigned i = 0U; i < 2U; ++i) element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->state == TRACK_ST_NORMAL);
    element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->state == TRACK_ST_LOST);
    assert(Line_Get()->element == LINE_E_SEARCH && Line_Get()->element_first == 0x08U);
    element_frame(&t, 0x10U, 0, 0.0f);
    for (unsigned i = 0U; i < 24U; ++i) element_frame(&t, 0U, 0, -200.0f);
    assert(Line_Get()->element == LINE_E_SEARCH && Line_Get()->state == TRACK_ST_LOST);
    assert(Line_Get()->steer > 0.0f);
    element_frame(&t, 0U, 0, -300.0f);
    assert(Line_Get()->element == LINE_E_BRAKE && Line_Get()->steer == 0.0f);

    for (unsigned i = 0U; i < 5U; ++i) element_frame(&t, 0U, 3, 0.0f);
    assert(Line_Get()->element == LINE_E_BACK);
    for (unsigned i = 0U; i < 5U; ++i) element_frame(&t, 0U, -4, 0.0f);
    assert(Line_Get()->element == LINE_E_BRAKE);
    element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_NORMAL && Line_Get()->state == TRACK_ST_LOST);
    assert(Line_Get()->speed > 0.0f && Line_Get()->steer > 0.0f);

    Line_Start(t);
    element_frame(&t, 0x04U, 0, 0.0f);
    for (unsigned i = 0U; i < 3U; ++i) element_frame(&t, 0U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_SEARCH && Line_Get()->element_first == 0x04U);
    nearf(Line_Get()->turn_duty, params->element_search_turn_duty);
    element_frame(&t, 0x04U, 0, 0.0f);
    assert(Line_Get()->element == LINE_E_NORMAL && Line_Get()->state == TRACK_ST_NORMAL);
    nearf(Line_Get()->turn_duty, 0.0f);
    puts("PASS: ordinary loss uses angle and retains the recovery time limits");
}

static void test_line_120_recovery_stages(void)
{
    uint32_t t = 100U;
    static const struct {
        int side;
        uint8_t exit_mask;
    } cases[] = {
        {-1, 0x04U}, {-1, 0x08U}, {1, 0x04U}, {1, 0x02U}
    };
    for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        int side = cases[i].side;
        uint8_t exit_mask = cases[i].exit_mask;
        uint8_t edge = side < 0 ? 0x01U : 0x10U;
        uint8_t inside = side < 0 ? 0x02U : 0x08U;
        Line_Init();
        LineParams *p = Line_GetParams();
        p->start_ramp_ms = 0U;
        p->corner120.hold_ms = 10U;
        p->corner120.ramp = 0.0f;
        p->corner120.back_brake_ms = 20U;
        p->corner120.back_speed = 4.0f;
        p->corner120_back_angle = 35.0f;
        p->corner120_straight_back_speed = 2.8f;
        p->corner120_straight_back_counts = 30U;
        p->element_turn120 = 42.0f;
        Line_Start(t);

        element_frame(&t, edge, 0, 0.0f);
        element_frame(&t, 0U, 0, 0.0f);
        element_frame(&t, 0U, 0, -side * 5100.0f);
        assert(Line_Get()->element == LINE_E_BRAKE);
        element_frame(&t, 0U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_BACK);
        nearf(Line_Get()->speed, -2.1f);
        nearf(Line_Get()->steer, -side * 3.8f);

        element_frame(&t, 0U, 0, -side * 4000.0f);
        assert(Line_Get()->element == LINE_E_BACK);
        element_frame(&t, 0x04U, -80, side * 5000.0f);
        assert(Line_Get()->element == LINE_E_BACK);
        element_frame(&t, 0x04U, -40, side * 2600.0f);
        assert(Line_Get()->element == LINE_E_BACK_STRAIGHT && Line_Get()->reset_speed);
        nearf(Line_Get()->speed, -2.8f);
        nearf(Line_Get()->steer, 0.0f);
        /* Count net reverse distance from entry, ignoring optical corner masks. */
        element_frame(&t, 0x03U, 5, 0.0f);
        element_frame(&t, 0x04U, -34, 0.0f);
        assert(Line_Get()->element == LINE_E_BACK_STRAIGHT);
        nearf(Line_Get()->steer, 0.0f);
        element_frame(&t, 0x04U, -1, 0.0f);
        assert(Line_Get()->element == LINE_E_BRAKE);

        element_frame(&t, 0x04U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_BRAKE);
        element_frame(&t, exit_mask, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        nearf(Line_Get()->speed, 3.25f);
        nearf(Line_Get()->steer, side * 2.5f);

        element_frame(&t, exit_mask, 0, -side * 2400.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        p->corner120_forward_speed = 4.0f;
        element_frame(&t, inside, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        nearf(Line_Get()->speed, 4.0f);
        nearf(Line_Get()->steer, side * 2.5f);
        p->corner120_forward_steer = 3.5f;
        element_frame(&t, 0x06U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_TURN);
        nearf(Line_Get()->speed, 4.0f);
        nearf(Line_Get()->steer, side * 3.5f);
        if (exit_mask == 0x04U) {
            element_frame(&t, 0x04U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_TURN);
            if (side < 0) {
                /* The inside spot keeps turning past the old fixed-angle limit. */
                element_frame(&t, inside, 0, -side * 3100.0f);
                assert(Line_Get()->element == LINE_E_TURN);
            }
        }
        element_frame(&t, exit_mask, 0, exit_mask == 0x04U ? -side * 200.0f : 0.0f);
        assert(Line_Get()->element == LINE_E_NORMAL && Line_Get()->state == TRACK_ST_NORMAL);
        assert(Line_Get()->reset_speed);
        nearf(Line_Get()->turn_duty, 0.0f);
        if (exit_mask != 0x04U) assert(side * Line_Get()->steer < 0.0f);
    }

    for (unsigned skip_straight = 0U; skip_straight <= 1U; ++skip_straight) {
        Line_Init();
        LineParams *p = Line_GetParams();
        p->start_ramp_ms = 0U;
        p->corner120.hold_ms = 10U;
        p->corner120.back_brake_ms = 0U;
        p->corner120.turn_ms = 100U;
        p->corner120_straight_back_ms = 50U;
        if (skip_straight) p->corner120_straight_back_counts = 0U;
        Line_Start(t);
        element_frame(&t, 0x10U, 0, 0.0f);
        element_frame(&t, 0U, 0, 0.0f);
        element_frame(&t, 0U, 0, -5100.0f);
        element_frame(&t, 0U, 0, 0.0f);
        element_frame(&t, 0U, 0, 7100.0f);
        if (skip_straight) {
            assert(Line_Get()->element == LINE_E_BRAKE);
            element_frame(&t, 0U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_TURN);
            for (unsigned tick = 0U; tick < 9U; ++tick) element_frame(&t, 0U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_TURN);
        } else {
            for (unsigned tick = 0U; tick < 4U; ++tick) element_frame(&t, 0U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_BACK_STRAIGHT);
            element_frame(&t, 0U, 0, 0.0f);
            assert(Line_Get()->element == LINE_E_BRAKE);
        }
        element_frame(&t, 0U, 0, 0.0f);
        assert(Line_Get()->element == LINE_E_NORMAL && Line_Get()->state == TRACK_ST_LOST);
        assert(Line_Get()->speed > 0.0f);
    }
    puts("PASS: 120-degree turn-back, net straight distance, mirrored optical exit and timeout fallback");
}

static void test_line_turn_reserves_balance_output(void)
{
    Param_Init();
    g_params.angle_kp = 10.0f;
    g_params.angle_kd = 0.0f;
    g_params.angle_out_offset = 0.0f;
    g_params.speed_kp = 0.0f;
    g_params.speed_ki = 0.0f;
    g_params.turn_kp = 10.0f;
    g_params.turn_ki = 0.0f;
    Balance_Init();
    Balance_Enable();
    Balance_SetLineMode(1U);
    Balance_SetLineSteer(10.0f);
    Balance_SetLineTurnLimit(BAL_LINE_TURN_REENTRY, 50.0f);
    Balance_AngleStep(9.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->turn_out, 20.0f);
    Balance_AngleStep(9.0f);
    assert(Balance_Get()->left == -100);
    assert(Balance_Get()->right == -80);
    Balance_SetLineTurnLimit(BAL_LINE_TURN_DEFAULT, 0.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->turn_out, g_params.turn_out_max);

    Balance_SetLineTurnLimit(BAL_LINE_TURN_HEADING, 24.0f);
    Balance_AngleStep(0.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->turn_out, 24.0f);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->right - Balance_Get()->left == 24);
    Balance_AngleStep(9.0f);
    assert(Balance_Get()->left == -100 && Balance_Get()->right == -80);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->right - Balance_Get()->left == 24);
    Balance_SetLineTurnLimit(BAL_LINE_TURN_DEFAULT, 0.0f);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->right - Balance_Get()->left == (int)g_params.turn_out_max);

    Balance_ResetSpeedLoop();
    Balance_SetLineTurnLimit(BAL_LINE_TURN_PIVOT, 70.0f);
    Balance_SetLineSteer(70.0f);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->left == -35 && Balance_Get()->right == 35);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->turn_out, 70.0f);
    Balance_AngleStep(9.0f);
    assert(Balance_Get()->left == -100 && Balance_Get()->right == -80);
    Balance_SetLineSteer(-70.0f);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->left == 35 && Balance_Get()->right == -35);
    Balance_ResetSpeedLoop();
    Balance_SetLineTurnLimit(BAL_LINE_TURN_DEFAULT, 0.0f);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->left == 0 && Balance_Get()->right == 0);
    puts("PASS: tight turn uses only PWM headroom left by pitch control");
}

static void test_line_search_turn_limit(void)
{
    Param_Init();
    g_params.angle_out_offset = 0.0f;
    g_params.speed_kp = 0.0f;
    g_params.speed_ki = 0.0f;
    g_params.turn_kp = 10.0f;
    g_params.turn_ki = 0.0f;
    g_params.turn_gyro = 1.0f;
    Balance_Init();
    Balance_Enable();
    Balance_SetLineMode(1U);
    Balance_SetLineSteer(10.0f);
    Balance_SetYawRate(-10.0f);
    Balance_SetLineTurnLimit(BAL_LINE_TURN_SEARCH, 22.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->turn_out, 22.0f);
    assert(Balance_GetPidStatus().turn.actual > 0.0f);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->right - Balance_Get()->left == 22);

    Balance_SetLineTurnLimit(BAL_LINE_TURN_DEFAULT, 0.0f);
    Balance_AngleStep(0.0f);
    assert(Balance_Get()->right - Balance_Get()->left == (int)g_params.turn_out_max);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->turn_out, g_params.turn_out_max);

    Balance_SetLineTurnLimit(BAL_LINE_TURN_REENTRY, 40.0f);
    Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_GetPidStatus().turn.actual, 0.0f);
    nearf(Balance_Get()->turn_out, 40.0f);
    puts("PASS: search PWM cap applies only until handoff and preserves the feedback mode");
}

static void test_pid_feedback(void)
{
    Param_Init();
    Balance_Init();
    Balance_Enable();
    assert(Balance_GetPidStatus().valid == 0U);

    now_ms = 10U;
    Balance_AngleStep(1.25f);
    BalancePidStatus reading = Balance_GetPidStatus();
    assert(reading.valid == 1U && reading.angle_ms == 10U);
    nearf(reading.angle.target, 0.0f);
    nearf(reading.angle.actual, 1.25f);

    Balance_SetLineMode(1U);
    Balance_SetLineSpeed(6.0f);
    Balance_SetLineSteer(-2.0f);
    now_ms = 50U;
    Balance_SpeedStep(4.0f, 2.0f);
    float next_angle_target = Balance_Get()->speed_out;
    assert(next_angle_target != 0.0f);
    reading = Balance_GetPidStatus();
    assert(reading.valid == 7U && reading.angle_ms == 10U && reading.speed_ms == 50U);
    nearf(reading.angle.target, 0.0f);
    nearf(reading.speed.target, 6.0f);
    nearf(reading.speed.actual, 3.0f);
    nearf(reading.turn.target, -2.0f);
    nearf(reading.turn.actual, 2.0f);

    now_ms = 60U;
    Balance_AngleStep(0.5f);
    reading = Balance_GetPidStatus();
    assert(reading.angle_ms == 60U && reading.speed_ms == 50U);
    nearf(reading.angle.target, next_angle_target);
    nearf(reading.angle.actual, 0.5f);
    Balance_Disable();
    assert(Balance_GetPidStatus().valid == 0U);
    Balance_Enable();
    assert(Balance_GetPidStatus().valid == 0U);
    puts("PASS: PID feedback pairs, angle target timing and re-enable");
}

static void test_pivot_command_control(void)
{
    Param_Init();
    Balance_Init();
    Balance_Enable();
    Balance_StartTurnTest(90.0f, 1000U, 70.0f);
    nearf(Balance_PivotTestStep(-45.0f, 1U), 70.0f);
    nearf(Balance_PivotTestStep(5.0f, 1U), 70.0f);
    nearf(Balance_PivotTestStep(-50.0f, 1U), 0.0f);
    nearf(Balance_PivotTestStep(0.0f, 1U), 0.0f);

    Balance_StartTurnTest(-90.0f, 1000U, 70.0f);
    nearf(Balance_PivotTestStep(89.0f, 1U), -70.0f);
    nearf(Balance_PivotTestStep(1.0f, 1U), 0.0f);

    uint32_t before = now_ms;
    Balance_StartTurnTest(90.0f, 1000U, 70.0f);
    now_ms += 1000U;
    nearf(Balance_PivotTestStep(0.0f, 1U), 0.0f);
    now_ms = before;

    Balance_StartTurnTest(90.0f, 1000U, 70.0f);
    Balance_CancelPivotTest();
    nearf(Balance_PivotTestStep(0.0f, 1U), 0.0f);
    Balance_StartTurnTest(90.0f, 1000U, 70.0f);
    nearf(Balance_PivotTestStep(0.0f, 0U), 0.0f);
    assert(Balance_IsEnabled());
    Balance_Disable();
    puts("PASS: pivot test yaw signs, timeout, cancel and interlock");
}

/* 预建图循迹：里程积分 + Pure Pursuit 的符号 */
static void test_map_track(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;

    Param_Init();
    g_params.map_cpm = 10.0f;        /* 10 counts/mm */
    g_params.map_track_mm = 100.0f;
    g_params.map_ld_mm = 100.0f;
    g_params.map_kff = 1.0f;
    g_params.map_kpos = 0.0f;
    g_params.map_speed = 8.0f;

    Map_Init();
    Map_ClearPath();

    /* 路径沿 +X 直行 2 米，车放在原点朝 0 度 */
    Map_AddPoint(0, 0);
    Map_AddPoint(1000, 0);
    Map_AddPoint(2000, 0);
    Map_SetPose(0, 0, 0.0f);
    /* 必须先进地图模式：MAP_OFF 时 Map_Step 直接返回，下面的曲率断言就成了空检查。 */
    Map_SetMode(MAP_OPEN);

    /* 每拍左右各 100 计数 = 10mm；跑 50 拍 = 500mm
     * 该用例只验证"计数 -> 毫米"的换算，显式关掉打滑修正（M_OSCALE=1） */
    g_params.map_oscale = 1.0f;
    enc.speed_l = 100;
    enc.speed_r = 100;
    for (uint32_t i = 1U; i <= 50U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }
    m = Map_Get();
    nearf(m->odo_mm, 500.0f);
    nearf(m->x_mm, 500.0f);
    nearf(m->y_mm, 0.0f);
    /* 沿直线走：期望曲率应接近 0，转向量很小 */
    nearf(m->kappa, 0.0f);

    /* 前视距离必须是 M_SPEED×30 = 180mm，不能被 100mm 下限吃掉。
     * 2026-11-24 实车就是这个坑：M_SPEED=6 时 Ld 恒为 100mm，
     * κ 的比例段只剩 ±28mm，车一跑偏就只会打满舵，最后在直角处 BLK 停机。
     * 车正好在线上，所以「到前视点的距离²」就等于 Ld²。 */
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 200.0f;
    Map_Step(&photo, &enc, 0.0f, 600U);
    m = Map_Get();
    assert(m->tgt_d2 > 30000.0f && m->tgt_d2 < 34000.0f);   /* 180mm ± 5mm */

    /* 路径朝 +Y，车头朝 45°（偏右 45°，未超 75° 保护线）
     * → 目标在车的左侧 → 应当左转 → steer < 0（steer>0 是左轮更快、右转） */
    Map_ClearPath();
    Map_AddPoint(500, 0);
    Map_AddPoint(500, 300);
    Map_SetPose(500, 0, 45.0f);
    Map_SetMode(MAP_OPEN);
    Map_RunStart();
    Map_Step(&photo, &enc, 0.0f, 100U);     /* 建立发车斜坡基准 */
    Map_Step(&photo, &enc, 0.0f, 1000U);
    m = Map_Get();
    assert(m->kappa > 0.0f);
    assert(m->steer < 0.0f);

    /* 路径朝 −Y，车头朝 −45° → 目标在车的右侧 → 应当右转 → steer > 0 */
    Map_ClearPath();
    Map_AddPoint(500, 0);
    Map_AddPoint(500, -300);
    Map_SetPose(500, 0, -45.0f);
    Map_SetMode(MAP_OPEN);
    Map_RunStart();
    Map_Step(&photo, &enc, 0.0f, 110U);
    Map_Step(&photo, &enc, 0.0f, 1010U);
    m = Map_Get();
    assert(m->kappa < 0.0f);
    assert(m->steer > 0.0f);

    /* 车头与路径差 180°：必须被方向保护挡住，不输出转向也不输出速度 */
    Map_ClearPath();
    Map_AddPoint(500, 0);
    Map_AddPoint(500, 300);
    Map_SetPose(500, 0, 270.0f);
    Map_SetMode(MAP_OPEN);
    Map_RunStart();
    Map_Step(&photo, &enc, 0.0f, 120U);
    Map_Step(&photo, &enc, 0.0f, 1020U);
    m = Map_Get();
    assert(m->blocked == 1U);
    assert(m->steer == 0.0f);
    assert(m->speed == 0.0f);

    /* 偏航阻尼符号：M_KFF=0 关掉前馈，只剩 +Kyaw*GZ。
     * GZ>0 是逆时针，应出右转指令（steer>0）去抵抗；GZ<0 反之。 */
    g_params.map_kff = 0.0f;
    g_params.map_kyaw = 0.06f;
    for (int dir = -1; dir <= 1; dir += 2) {
        Map_ClearPath();
        Map_AddPoint(0, 0);
        Map_AddPoint(2000, 0);
        Map_SetPose(0, 0, 0.0f);
        Map_SetMode(MAP_OPEN);
        Map_RunStart();
        for (uint32_t i = 1U; i <= 10U; ++i) {
            Map_Step(&photo, &enc, 30.0f * (float)dir, 2000U + (i * 10U));
        }
        m = Map_Get();
        assert((m->steer * (float)dir) > 0.1f);
    }
    g_params.map_kff = 1.0f;

    Map_SetMode(MAP_OFF);
    /* 位姿修正：混合模式下光电横向偏差要拉回地图位姿，纯开环不受影响 */
    {
        PhotoState phy = {0};
        phy.lost = 0U;
        phy.pos = 50;          /* 线在车右侧 -> 车实际在线的左侧 */
        phy.active = 3U;
        phy.mask = 0x0E;

        /* 用一条直线段测：弯道里光电是被 MAP_PHOTO_KAPPA_GATE 关掉的，
         * 拿弯道测会测不到东西。直线 y=0，左法向 = +Y。 */
        Map_Init();
        Map_ClearPath();
        Map_AddPoint(0, 0);
        Map_AddPoint(1000, 0);
        Map_AddPoint(2000, 0);
        Map_SetPose(500, 0, 0.0f);
        Map_SetMode(MAP_HYBRID);
        Map_RunStart();
        for (uint32_t k = 0U; k < 20U; ++k) {
            Map_Step(&phy, &enc, 0.0f, 2000U + (k * 10U));
        }
        m = Map_Get();
        assert(m->y_mm > 8.0f);            /* 位姿被拉向 +Y（车在线的左侧） */
        assert(m->y_mm < 20.0f);
        {
            for (uint32_t k = 20U; k < 200U; ++k) {
                Map_Step(&phy, &enc, 0.0f, 2000U + (k * 10U));
            }
            m = Map_Get();
            /* 收敛到 pos×MAP_POS_MM = 50×0.25 = 12.5mm 就停住。
             * 老写法（每拍无脑加 KPOSE×pos）在这里会一路涨到几千毫米 ——
             * 2026-11-25 实车就是被它把位姿推下赛道的。 */
            assert(m->y_mm > 11.0f && m->y_mm < 14.0f);
        }

        Map_Init();
        Map_ClearPath();
        Map_AddPoint(0, 0);
        Map_AddPoint(1000, 0);
        Map_AddPoint(2000, 0);
        Map_SetPose(500, 0, 0.0f);
        Map_SetMode(MAP_OPEN);
        Map_RunStart();
        for (uint32_t k = 0U; k < 20U; ++k) {
            Map_Step(&phy, &enc, 0.0f, 3000U + (k * 10U));
        }
        m = Map_Get();
        nearf(m->y_mm, 0.0f);              /* 纯开环不能被光电拖动 */
    }

    puts("PASS: map odometry integration, steer sign and yaw damping sign");
}

/* 最近点搜索窗口（2026-11-24）：全局扫描 kFull 的 342 段，72MHz 软浮点下约
 * 4ms/拍，占掉 10ms 控制周期四成。改成「以上一次的段号为中心开窗口 + 位姿跳变
 * 时退回全局」。这里锁住两个行为，防止优化把地图跑偏：
 *   ① 正常行驶时窗口能一路跟上；
 *   ② MPOS 把位姿挪到窗口外时必须退回全局扫描，不能卡在旧段号。 */
static void test_map_nearest_search(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;

    Param_Init();
    g_params.map_cpm = 1.0f;         /* 1 计数 = 1mm，便于算位置 */
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 4.0f;
    g_params.map_ld_mm = 60.0f;
    g_params.map_kpos = 0.0f;
    g_params.map_kpose = 0.0f;

    Map_Init();
    Map_ClearPath();
    /* 90 个点、间距 20mm，沿 +X 排到 1780mm */
    for (int16_t i = 0; i < 90; ++i) {
        assert(Map_AddPoint((int16_t)(i * 20), 0) == 1U);
    }
    Map_SetPose(0, 0, 0.0f);
    Map_SetMode(MAP_OPEN);
    assert(Map_RunStart() == 0U);

    /* 车不动：最近点停在 0 段 */
    Map_Step(&photo, &enc, 0.0f, 10U);
    assert(Map_Get()->wp == 0U);

    /* 每拍前进 20mm，40 拍走 800mm -> 第 40 段 */
    enc.speed_l = 20;
    enc.speed_r = 20;
    for (uint32_t i = 1U; i <= 40U; ++i) {
        Map_Step(&photo, &enc, 0.0f, 10U + (i * 10U));
    }
    m = Map_Get();
    assert(m->wp >= 38U && m->wp <= 41U);

    /* 位姿被 MPOS 挪到 1600mm（远超 ±12 段窗口）-> 必须全局兜底 */
    enc.speed_l = 0;
    enc.speed_r = 0;
    Map_SetPose(1600, 0, 0.0f);
    Map_Step(&photo, &enc, 0.0f, 5000U);
    m = Map_Get();
    assert(m->wp >= 78U && m->wp <= 82U);

    /* 走到终点必须真正退出运行：否则上报 RUN=2、速度恒 0，
     * 上位机看不出已结束，再点发车还会静默无动作。 */
    Map_SetPose(1770, 0, 0.0f);
    assert(Map_RunStart() == 0U);
    Map_Step(&photo, &enc, 0.0f, 6000U);
    m = Map_Get();
    assert(m->finished == 1U);
    assert(Map_IsRunning() == 0U);
    assert(m->speed == 0.0f && m->steer == 0.0f);
    /* 未重新摆位前不许再发车（要报 FIN，而不是假装发车成功） */
    assert(Map_RunStart() == 3U);
    /* 重新点起点后可以再来一轮 */
    Map_SetPose(0, 0, 0.0f);
    assert(Map_RunStart() == 0U);

    /* Map_SetTrack 的"摆过位姿没有"必须用标志判断，不能用 (x,y)!=(0,0)：
     * 车正好放在原点是合法位姿。 */
    Map_Init();
    Map_SetTrack(0);
    assert(Map_Get()->ready == 0U);        /* 没摆过位姿 -> 不假装 ready */
    Map_SetPose(0, 0, 0.0f);
    assert(Map_Get()->ready == 1U);
    Map_SetTrack(0);
    assert(Map_Get()->ready == 1U);        /* 原点也要重选环线 */
    puts("PASS: nearest-point windowed search, finish gate and pose-flag track select");
}

/* 闭环路径（2026-11-24）：kFull / SmallFull 的首尾是同一个点，所以
 *   ① 前视点必须能绕回第 0 个点继续量，不能截在末点上（否则 DS 从 Ld²
 *      掉到几十毫米，转向在发车线附近突然变急）；
 *   ② 终点不能按"到达末点"判，否则只有正好从发车线起步才算一圈 ——
 *      实车从第 268 段起步，跑 3640mm 就被判终点停住了。
 * 这里用一个半径 500mm、36 段的圆环，按 v/R 给偏航角速度，让推算位姿
 * 真的沿环走一圈，检查「中途不判终点」+「绕回起点才判终点」。 */
static void test_map_closed_loop(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    const float pi = 3.14159265f;
    const int16_t R = 500;
    const int N = 36;                          /* 36 段，每段 10° */
    float ld2;
    uint8_t finished_at = 0U;

    Param_Init();
    g_params.map_cpm = 1.0f;                   /* 1 计数 = 1mm */
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;                 /* → Ld = 180mm */
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.0f;
    g_params.map_kpose = 0.0f;
    ld2 = 180.0f * 180.0f;

    Map_Init();
    Map_ClearPath();
    /* 圆心原点、半径 500mm，逆时针 36 段；最后一个点回到第一个点 → 闭环 */
    for (int i = 0; i <= N; ++i) {
        float a = (2.0f * pi * (float)i) / (float)N;
        int16_t x = (int16_t)((float)R * cosf(a));
        int16_t y = (int16_t)((float)R * sinf(a));
        assert(Map_AddPoint(x, y) == 1U);
    }
    /* 车放在 (500,0)，沿逆时针切线方向（+Y）朝北 */
    Map_SetPose(R, 0, 90.0f);
    Map_SetMode(MAP_OPEN);
    assert(Map_RunStart() == 0U);

    /* 每拍走 5mm，角速度 = v/R = 1 rad/s = 57.3°/s → 每 628 拍走完一圈 */
    enc.speed_l = 5;
    enc.speed_r = 5;
    for (uint32_t i = 1U; i <= 700U; ++i) {
        Map_Step(&photo, &enc, 57.29578f, i * 10U);
        m = Map_Get();
        assert(m->blocked == 0U);
        if (finished_at == 0U) {
            /* 前视点全程都不许塌掉（含跨过首尾接缝的那一段） */
            assert(m->tgt_d2 > (ld2 * 0.75f));
            /* 没走够 3/4 圈之前不许判终点 */
            if (i < 480U) {
                assert(m->finished == 0U);
            }
            if (m->finished != 0U) {
                assert(i > 560U);              /* 必须真的跑够一圈 */
                finished_at = (uint8_t)i;
                assert(Map_IsRunning() == 0U);
                nearf(m->speed, 0.0f);
                nearf(m->steer, 0.0f);
            }
        }
    }
    assert(finished_at != 0U);                 /* 一圈之内必须判到终点 */
    /* 跑完再发车要报"已走完"，MPOS 之后才能再来一轮 */
    assert(Map_RunStart() == 3U);
    Map_SetPose(R, 0, 90.0f);
    assert(Map_RunStart() == 0U);
    puts("PASS: closed path wraps lookahead and finishes on returning to start");
}

/* 按【路径几何曲率】限速（2026-11-24）。
 * 锁住三件事：
 *   ① 直道必须跑到 M_SPEED —— 旧实现用控制曲率打折，车一偏就饱和，
 *      全程被压到 0.70×，日志里 SP 恒为 4.2；
 *   ② 弯道要真的降速（v = sqrt(a/κ)）；
 *   ③ M_ALAT 调大，弯道速度要跟着变大。 */
static void test_map_curve_speed(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_alat = 80.0f;
    g_params.map_speed_min = 0.5f;
    g_params.map_kpos = 0.0f;
    g_params.map_kpose = 0.0f;

    Map_Init();
    Map_ClearPath();
    /* 先直走 400mm，再 90° 向上 */
    assert(Map_AddPoint(0, 0) == 1U);
    assert(Map_AddPoint(100, 0) == 1U);
    assert(Map_AddPoint(200, 0) == 1U);
    assert(Map_AddPoint(300, 0) == 1U);
    assert(Map_AddPoint(300, 100) == 1U);
    assert(Map_AddPoint(300, 200) == 1U);
    assert(Map_AddPoint(300, 300) == 1U);
    Map_SetPose(0, 0, 0.0f);
    Map_SetMode(MAP_OPEN);
    assert(Map_RunStart() == 0U);

    /* 车停在 (0,0)：前方 300mm 都在直线上，曲率应≈0、速度应到 M_SPEED */
    for (uint32_t i = 1U; i <= 120U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }
    m = Map_Get();
    nearf(m->kappa_path, 0.0f);
    nearf(m->speed, 6.0f);

    /* 挪到 (100,0)：前方 150~300mm 正好跨过那个直角 -> 必须降速 */
    Map_SetPose(100, 0, 0.0f);
    for (uint32_t i = 121U; i <= 200U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }
    m = Map_Get();
    assert(m->kappa_path > 0.001f);           /* 路径曲率真的被算出来 */
    assert(m->speed < 3.0f);                  /* 明显低于直道的 6 */
    {
        float slow = m->speed;

        /* 同样的弯，把横向加速度预算调大 10 倍 -> 弯里应该明显更快 */
        g_params.map_alat = 800.0f;
        for (uint32_t i = 201U; i <= 280U; ++i) {
            Map_Step(&photo, &enc, 0.0f, i * 10U);
        }
        m = Map_Get();
        assert(m->speed > slow + 1.0f);
    }
    puts("PASS: speed planned from path curvature (straight fast / corner slow)");
}

/* 圆角矩形：给定弧长 s，返回位置（mm）与航向（度）。测试用真值模型。 */
#define RR_W   800.0f
#define RR_H   500.0f
#define RR_CR   80.0f
#define RR_LS  (RR_W - 2.0f * RR_CR)
#define RR_HS  (RR_H - 2.0f * RR_CR)
#define RR_LA  (1.57079633f * RR_CR)

static void rr_at(float s, float *x, float *y, float *hd)
{
    float t = s;

    while (t < 0.0f) {
        t += (4.0f * RR_LA) + (2.0f * RR_LS) + (2.0f * RR_HS);
    }
    while (t >= ((4.0f * RR_LA) + (2.0f * RR_LS) + (2.0f * RR_HS))) {
        t -= (4.0f * RR_LA) + (2.0f * RR_LS) + (2.0f * RR_HS);
    }
    /* ① 下边直线：y=0，x 从 CR 到 W-CR，方向 0° */
    if (t < RR_LS) {
        *x = RR_CR + t;
        *y = 0.0f;
        *hd = 0.0f;
        return;
    }
    t -= RR_LS;
    /* ② 右下角圆弧：从 -90° 转到 0° */
    if (t < RR_LA) {
        float a = -1.57079633f + (t / RR_CR);
        *x = (RR_W - RR_CR) + (RR_CR * cosf(a));
        *y = RR_CR + (RR_CR * sinf(a));
        *hd = (a * 57.29578f) + 90.0f;
        return;
    }
    t -= RR_LA;
    /* ③ 右边直线：x=W，方向 90° */
    if (t < RR_HS) {
        *x = RR_W;
        *y = RR_CR + t;
        *hd = 90.0f;
        return;
    }
    t -= RR_HS;
    /* ④ 右上角圆弧 */
    if (t < RR_LA) {
        float a = (t / RR_CR);
        *x = (RR_W - RR_CR) + (RR_CR * cosf(a));
        *y = (RR_H - RR_CR) + (RR_CR * sinf(a));
        *hd = (a * 57.29578f) + 90.0f;
        return;
    }
    t -= RR_LA;
    /* ⑤ 上边直线：方向 180° */
    if (t < RR_LS) {
        *x = (RR_W - RR_CR) - t;
        *y = RR_H;
        *hd = 180.0f;
        return;
    }
    t -= RR_LS;
    /* ⑥ 左上角圆弧 */
    if (t < RR_LA) {
        float a = 1.57079633f + (t / RR_CR);
        *x = RR_CR + (RR_CR * cosf(a));
        *y = (RR_H - RR_CR) + (RR_CR * sinf(a));
        *hd = (a * 57.29578f) + 90.0f;
        return;
    }
    t -= RR_LA;
    /* ⑦ 左边直线：方向 270° */
    if (t < RR_HS) {
        *x = 0.0f;
        *y = (RR_H - RR_CR) - t;
        *hd = 270.0f;
        return;
    }
    t -= RR_HS;
    /* ⑧ 左下角圆弧：270° -> 360° */
    {
        float a = 3.14159265f + (t / RR_CR);
        *x = RR_CR + (RR_CR * cosf(a));
        *y = RR_CR + (RR_CR * sinf(a));
        *hd = (a * 57.29578f) + 90.0f;
    }
}

/* 圈末自校准：编码器里程比真实地面距离多算 40%（M_OSCALE 故意调成 1.40），
 * 跑完一圈回到起点时，必须能反推出"路径长 / 推算里程 ≈ 1/1.4"，
 * 并把 M_OSCALE 自动修正回接近 1.0。
 *
 * 为什么只能靠"回到起点"这一件事：车上看不到地面走了多远，编码器只知道
 * 轮子转了多少，两者之比就是打滑比。位姿误差是绕发车点按比例的相似变换，
 * 所以"回到起点"这个事件本身是准的，用它对里程做比例校准在数学上成立。 */
static void test_map_lap_calibration(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    const float ds_true = 5.0f;                 /* 每拍真走 5mm */
    const float total = (4.0f * RR_LA) + (2.0f * RR_LS) + (2.0f * RR_HS);
    float s_true = 0.0f;
    uint16_t finished_at = 0U;

    Param_Init();
    g_params.map_cpm = 1.0f;                    /* 1 计数 = 1mm */
    g_params.map_oscale = 1.40f;                /* 故意偏大 40% */
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_alat = 80.0f;
    g_params.map_speed_min = 0.5f;
    g_params.map_kpos = 0.0f;
    g_params.map_kpose = 0.0f;

    Map_Init();
    Map_ClearPath();
    for (float s = 0.0f; s < total; s += 40.0f) {
        float px;
        float py;
        float ph;

        rr_at(s, &px, &py, &ph);
        assert(Map_AddPoint((int16_t)px, (int16_t)py) == 1U);
    }
    assert(Map_AddPoint((int16_t)RR_CR, 0) == 1U);   /* 回到起点 -> 闭环 */

    Map_SetPose((int16_t)RR_CR, 0, 0.0f);
    Map_SetMode(MAP_OPEN);
    assert(Map_RunStart() == 0U);

    enc.speed_l = (int16_t)ds_true;             /* 编码器报的就是真实轮转 */
    enc.speed_r = (int16_t)ds_true;

    for (uint32_t i = 1U; (i <= 900U) && (finished_at == 0U); ++i) {
        float h1;
        float h2;
        float dh;
        float qx;
        float qy;
        float tx;
        float ty;

        s_true += ds_true;
        rr_at(s_true, &tx, &ty, &h1);
        rr_at(s_true + ds_true, &qx, &qy, &h2);
        dh = h2 - h1;
        while (dh > 180.0f) {
            dh -= 360.0f;
        }
        while (dh < -180.0f) {
            dh += 360.0f;
        }

        Map_Step(&photo, &enc, dh * 100.0f, i * 10U);
        m = Map_Get();
        assert(m->blocked == 0U);
        if (m->finished != 0U) {
            finished_at = i;
        }
    }

    assert(finished_at != 0U);                  /* 一圈之内必须判到终点 */
    assert(m->calib > 0.68f && m->calib < 0.75f);          /* ≈ 1/1.40 */
    assert(g_params.map_oscale > 0.94f && g_params.map_oscale < 1.06f);
    assert(m->path_len > 2400.0f && m->path_len < 2520.0f);
    puts("PASS: lap closure auto-calibrates M_OSCALE (1.40 -> ~1.00)");
}

/* 混合模式的光电部分（照 line_track.c 的做法）：
 *   ① 车头朝向积分：贴线纠偏时把车头转了多少记下来，线回到中间时还回去
 *      （= 光电模式"到 00100 反转回正"那一项）
 *   ② 探头间隙：00000 持续不到 120ms 仍按"看得见线"处理（保持上次位置）
 *   ③ 超过 120ms 才认真丢线，此时光电项退出、由预建图接管
 */
static void test_hybrid_control(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.15f;
    g_params.map_khd = 0.15f;
    g_params.map_kyaw = 0.0f;
    g_params.map_kff = 1.0f;

    Map_Init();
    Map_ClearPath();
    for (int16_t i = 0; i <= 30; ++i) {
        assert(Map_AddPoint((int16_t)(i * 100), 0) == 1U);
    }
    Map_SetPose(500, 0, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.lost = 0U;
    photo.pos = 0;
    /* 目标速度要过两道：600ms 发车斜坡 + 0.12/拍 的加速斜率，
     * 大约 60 拍才到 6。先把这两道走完（车不动，编码器给 0）。 */
    for (uint32_t i = 1U; i <= 80U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }
    assert(Map_Get()->speed > 5.5f);

    /* ① 线偏右 50（车在左），同时车头在往逆时针转 60°/s，持续 300ms：
     * 这就是"为了追线把车头转了 18°"。 */
    photo.pos = 50;
    t = 800U;
    for (uint32_t i = 0U; i < 30U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 60.0f, t);
    }
    /* 线回到中间：P 项为 0，只该剩"把刚才那 18° 还回去"的朝向项。
     * 第一拍 D 项还在收尾（偏差从 50 掉到 0），所以看第二拍。 */
    photo.pos = 0;
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    m = Map_Get();
    assert(m->blocked == 0U);
    assert(m->steer_pos > 1.5f);          /* 往顺时针（>0）把转角还回去 */
    assert(m->steer > 1.5f);

    /* ② 探头间隙：黑带落在两个探头之间 -> 00000，但 50ms 内仍算看得见线 */
    photo.pos = 50;
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    photo.lost = 1U;                      /* 全白 */
    for (uint32_t i = 0U; i < 5U; ++i) {  /* 50ms < 120ms */
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->steer_pos > 3.0f);          /* 保持住上次位置，P 项还在出力 */
    nearf(m->lost_mm, 0.0f);              /* 间隙不计丢线里程 */

    /* ③ 伪丢线：间隙过了也不判丢线。
     * 上一帧是 pos=50（内侧探头），车不可能已经在带子外面 ——
     * 带子此刻只可能是卡在两个探头之间，光电环必须继续跑。 */
    enc.speed_l = 10;
    enc.speed_r = 10;
    for (uint32_t i = 0U; i < 12U; ++i) { /* 再 120ms，累计 170ms */
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->steer_pos > 3.0f);          /* 光电没退出 */
    nearf(m->lost_mm, 0.0f);              /* 伪丢线不累计丢线里程 */
    assert(m->blocked == 0U);
    assert(Map_IsRunning() != 0U);

    /* ④ 真丢线：上一帧是最外侧 pos=100（要跑出带子必须先压到这一路），
     * 120ms 之后才认真判丢线，光电退出、预建图接管，但不退出运行。 */
    photo.lost = 0U;
    photo.pos = 100;
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    photo.lost = 1U;
    for (uint32_t i = 0U; i < 14U; ++i) { /* 140ms > 间隙 */
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    nearf(m->steer_pos, 0.0f);            /* 光电退出 */
    assert(m->lost_mm > 5.0f);
    assert(m->blocked == 0U);
    assert(Map_IsRunning() != 0U);
    puts("PASS: hybrid heading integral + probe gap + false-loss vs real-loss split");
}

/* 直道/弯道分区（2026-11-25 用户决定）：**所有弯道纯预建图开环，
 * 只有直道让光电闭环**。判据来自生成器离线标好的 kFullZone 表，
 * 固件每拍只做一次数组索引。
 *
 * 下面两个点在 kFull 里的位置（坐标写死，因为测试不引入 track_path.h ——
 * 那会把 kFull/kLeft/kRight/kFullOpen 一串静态表整套重复编一遍）：
 *   WP=100 (970,1201) hd=0.0°   弯道，zone=1，且【不是】kFullOpen 拉直段，
 *                               所以能证明是新的分区逻辑在起作用；
 *   WP=20  (647,1951) hd=-138.3° 直道，zone=0。
 *
 * 断言：同一个光电输入（线偏右 50），弯道里光电一点都不参与、
 * 直道里正常参与，并且弯道速度乘上 M_CSPD。 */
static void test_map_zone_splits_mode(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.05f;
    g_params.map_kpos_d = 0.0f;
    g_params.map_khd = 0.0f;
    g_params.map_kyaw = 0.0f;
    g_params.map_cspd = 0.5f;

    /* ---------- ① 弯道：光电必须彻底退出 ---------- */
    Map_Init();
    Map_SetTrack(0U);
    Map_SetPose(970, 1201, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.lost = 0U;
    photo.pos = 50;                      /* 线明显偏右，光电想出力 */
    t = 0U;
    for (uint32_t i = 0U; i < 80U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->zone == 1U);               /* 分区表判为弯道 */
    nearf(m->steer_pos, 0.0f);           /* 光电一项都没进去 */
    /* pos_meas 现在只是"最后读数"，光电那一支不跑时也会照写，
     * 用来核对找线方向对不对 —— 它不参与出力，steer_pos 才是判据。 */
    nearf(m->pos_meas, 50.0f);
    nearf(m->lost_mm, 0.0f);             /* 弯道不累计丢线，不会被 1m 上限停车 */
    assert(m->speed <= 3.1f);            /* 6.0 × M_CSPD(0.5) */
    assert(m->blocked == 0U);
    assert(Map_IsRunning() != 0U);

    /* ---------- ② 直道：同一个 pos 立刻恢复闭环 ---------- */
    Map_RunStop();
    Map_Init();
    Map_SetTrack(0U);
    Map_SetPose(647, 1951, -138.3f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.pos = 50;
    t = 0U;
    for (uint32_t i = 0U; i < 80U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->zone == 0U);               /* 分区表判为直道 */
    /* P 项 = kpos×50 = 2.5；2026-11-26 起还叠加"航向误差回正"项
     * （M_KHDPOSE×车头-路径夹角，上限 ±3），这一项可能与本帧的位姿朝向反号，
     * 所以只核对"光电这一支确实在出力、且没有失控"。 */
    assert(fabsf(m->steer_pos) > 0.5f);
    assert(fabsf(m->steer_pos) < 6.0f);
    nearf(m->pos_meas, 50.0f);
    assert(m->speed > 5.5f);             /* 直道不乘 M_CSPD */
    puts("PASS: corner zones force open loop, straights keep the photo loop");
}

/* 混合模式丢线：前 250ms 不减速，之后降到 55%，推算里程超过 1m 才停。 */
static void test_hybrid_lost_line(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    float speed_at_200ms = 0.0f;

    Param_Init();
    g_params.map_cpm = 1.0f;             /* 1 计数 = 1mm */
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_speed_min = 0.5f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.15f;
    g_params.map_khd = 0.15f;
    g_params.map_kyaw = 0.0f;

    Map_Init();
    Map_ClearPath();
    for (int16_t i = 0; i <= 60; ++i) {
        assert(Map_AddPoint((int16_t)(i * 100), 0) == 1U);
    }
    Map_SetPose(0, 0, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    /* 先原地把发车斜坡走完（600ms）：这期间看得到线、编码器为 0，
     * 位置和丢线计时都不受影响。 */
    photo.lost = 0U;
    photo.pos = 0;
    for (uint32_t i = 1U; i <= 80U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }
    assert(Map_Get()->lost_mm == 0.0f);

    enc.speed_l = 10;                    /* 10mm/拍 */
    enc.speed_r = 10;
    /* 要跑出带子必须先压过最外侧那一路（pos=±100），
     * 否则按"伪丢线"处理、永远不判丢线（见 MAP_FALSE_LOST_WIN_MS）。 */
    photo.pos = 100;
    Map_Step(&photo, &enc, 0.0f, 810U);
    photo.lost = 1U;                     /* 从这一刻开始看不到线 */

    /* 150 拍：开头约 110ms 会被"探头间隙"吞掉（照 line_track 的做法：黑带
     * 落在两个探头之间时 00000 不算丢线），之后才真正开始计丢线里程，
     * 1m 上限大约在第 112 拍触发。 */
    for (uint32_t i = 1U; i <= 150U; ++i) {
        Map_Step(&photo, &enc, 0.0f, 800U + (i * 10U));
        m = Map_Get();
        assert(m->blocked == 0U);
        if (i == 20U) {
            speed_at_200ms = m->speed;   /* 还没到 250ms，不许减速 */
        }
        if (i == 80U) {
            /* 800mm 之前：已经降到底 55% */
            assert(m->speed > 2.9f && m->speed < 3.8f);
        }
    }
    nearf(speed_at_200ms, 6.0f);
    /* 120 拍 = 1200mm > 1m，必须已经停车 */
    m = Map_Get();
    nearf(m->speed, 0.0f);
    assert(m->lost_mm > 1000.0f);
    assert(Map_IsRunning() != 0U);       /* 是"停住"，不是退出运行 */
    puts("PASS: hybrid lost-line derates then stops after 1m of odometry");
}

/* 闭环段丢线搜索（照抄 line_track.c 的找线，2026-11-25 用户要求）。
 *
 * 核对四件事：
 *   ① 一过探头间隙(120ms)就接管转向，方向 = 丢线前最后一帧的 pos；
 *   ② 搜索期间地图转向被【替换】掉，steer 恰好等于 ±MAP_SEARCH_AMP；
 *   ③ 转头转够翻向阈值后翻【一次】，之后不再翻；
 *   ④ 8 秒还找不到 → 交回地图，而且不会每拍重开。 */
static void test_lost_line_search(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    float at_200ms = 0.0f;
    float at_2s = 0.0f;
    float at_10s = 0.0f;
    float at_13s = 0.0f;
    float steer_at_200ms = 0.0f;
    float prev_cp = 0.0f;
    uint8_t flips = 0U;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_speed_min = 0.5f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.05f;
    g_params.map_kpos_d = 0.0f;
    g_params.map_khd = 0.0f;
    g_params.map_kyaw = 0.0f;
    /* 关掉地图前馈：让 steer 只可能来自搜索。否则车转 80° 之后位姿偏差
     * 也会产生转向，就分不清"搜索接管"还是"地图自己在转弯"了。 */
    g_params.map_kff = 0.0f;
    g_params.map_dif = 1.8f;
    g_params.map_cpk = 0.05f;

    Map_Init();
    Map_ClearPath();
    for (int16_t i = 0; i <= 60; ++i) {
        assert(Map_AddPoint((int16_t)(i * 100), 0) == 1U);
    }
    Map_SetPose(0, 0, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    /* 丢掉线之前：线一直在右侧（pos=+60），顺便跑完发车斜坡。
     * 编码器一直是 0：位姿不动，地图自己算出来的 steer 前馈≈0，
     * 所以能干净地看出"搜索接管"把它整个换掉了。 */
    photo.lost = 0U;
    photo.pos = 100;                     /* 最外侧：这样才可能被判真丢线 */
    for (uint32_t i = 1U; i <= 80U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }

    /* 全白，同时车在以 100°/s 逆时针转（s_hd 用陀螺积分） */
    photo.lost = 1U;
    for (uint32_t i = 1U; i <= 1300U; ++i) {
        float cp;

        Map_Step(&photo, &enc, 100.0f, 800U + (i * 10U));
        m = Map_Get();
        cp = m->cp_fix;
        if (i == 20U) {                  /* 200ms：搜索刚起来 */
            at_200ms = cp;
            steer_at_200ms = m->steer;
        }
        if (i == 200U) {                 /* 2s：已经转过 80° 以上，翻向 */
            at_2s = cp;
        }
        if (i == 1000U) {                /* 10s：超过 8s 超时，交回地图 */
            at_10s = cp;
        }
        if (i == 1300U) {                /* 13s：lock 住，不许重开 */
            at_13s = cp;
        }
        if ((i >= 20U) && (i <= 900U)) {
            if ((prev_cp != 0.0f) && (cp != 0.0f) &&
                ((cp > 0.0f) != (prev_cp > 0.0f))) {
                ++flips;
            }
            prev_cp = cp;
        }
    }
    /* ① 方向 = 丢线前最后一帧（线在右 → 往右搜），一过间隙立刻有动作 */
    assert(at_200ms > 7.9f);
    /* ② 接管：不是叠加，而是整个替换成搜索差速 */
    assert(fabsf(steer_at_200ms) < 8.001f);
    assert(fabsf(steer_at_200ms) > 7.999f);
    /* ③ 转过 80° 翻一次 → 变成往左 */
    assert(at_2s < -7.9f);
    assert(flips == 1U);
    /* ④ 8s 超时交回地图，并且不会每拍重开 */
    nearf(at_10s, 0.0f);
    nearf(at_13s, 0.0f);
    puts("PASS: lost line hands over to a line_track-style search, then back to the map");
}

/* 混合模式「00100 回正种子」（2026-11-25 用户要求）。
 *
 * 原来真丢线后重新看到线会把 s_head 清零，于是一回到 00100：
 *   位置项 |pos|<死区 → 0；D 项被 s_rec_ms 关掉 900ms；航向项也被清零
 * —— 那一刻能用的出力是 0，车就带着歪掉的车头一直跑。
 * 现在改成用【车头与路径切向的夹角】播种，由 M_KHD 放大。
 *
 * WP 276 在闭合直道上，切向沿 -x（路径方向 180°）。
 *   车头 240° = 比路径左偏 60° → 种子被 40° 封顶 → 必须右打（steer_pos > 0）
 *   车头 120° = 比路径右偏 60° → 种子 -40°      → 必须左打（steer_pos < 0） */
static float rebound_case(float hd_deg, float *steer_out, float *head_out)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.05f;
    g_params.map_kpos_d = 0.0f;
    g_params.map_khd = 0.15f;
    g_params.map_kyaw = 0.0f;
    g_params.map_kff = 1.0f;
    g_params.map_dif = 1.8f;
    g_params.map_cpk = 0.05f;

    Map_Init();
    Map_SetTrack(0U);
    Map_SetPose(2706, 2413, hd_deg);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    /* 先把发车斜坡走完 */
    photo.lost = 0U;
    photo.pos = 0;
    for (uint32_t i = 1U; i <= 80U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }

    /* 最后一帧压到最外侧（真丢线的必要条件），再全白 400ms
     * （够 s_lost_ms > 0，不够 8s 超时） */
    photo.pos = 100;
    Map_Step(&photo, &enc, 0.0f, 810U);
    photo.lost = 1U;
    for (uint32_t i = 1U; i <= 40U; ++i) {
        Map_Step(&photo, &enc, 0.0f, 800U + (i * 10U));
    }

    /* 重新看到线、而且正好在 00100 → 这一拍必须播种子 */
    photo.lost = 0U;
    photo.pos = 0;
    Map_Step(&photo, &enc, 0.0f, 1300U);

    m = Map_Get();
    *steer_out = m->steer_pos;
    *head_out = m->head_int;
    return m->head_int;
}

static void test_rebound_seed(void)
{
    float steer = 0.0f;
    float head = 0.0f;

    /* 左偏 60° → 封顶 40°，右打 */
    (void)rebound_case(240.0f, &steer, &head);
    assert(head > 39.0f);                /* 封顶 40° */
    assert(head < 41.0f);
    assert(steer > 5.0f);                /* 0.15 × 40 ≈ 6 counts，右打 */

    /* 右偏 60° → -40°，左打 */
    (void)rebound_case(120.0f, &steer, &head);
    assert(head < -39.0f);
    assert(head > -41.0f);
    assert(steer < -5.0f);

    puts("PASS: re-acquiring at 00100 seeds a +/-40deg heading-error rebound");
}

/* 纠偏的两道上限（2026-11-25 第3版）。
 * 实测 15:11 日志：M_CPK=0.05 时 POS=±100 就给 CPF=±5.0，差速限幅只有 ±10.8，
 * 而且和地图转向反向时直接把弯抵掉一半（WP=5 STF=-4.9 → ST=-1.9）。
 * 这里让光电永远报 pos=+100 走完整圈，核对 cp_fix 始终不超过 ±4.0。 */
static void test_cp_fix_caps(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    float peak = 0.0f;
    float absf_prev = 0.0f;
    uint16_t last_wp = 0xFFFFU;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_speed_min = 3.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.05f;
    g_params.map_kpos_d = 0.0f;
    g_params.map_khd = 0.0f;
    g_params.map_kyaw = 0.0f;
    g_params.map_kff = 1.0f;
    g_params.map_dif = 1.8f;
    g_params.map_cpk = 0.05f;

    Map_Init();
    Map_SetTrack(0U);
    Map_SetPose(970, 1201, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    enc.speed_l = 5;
    enc.speed_r = 5;
    photo.lost = 0U;
    photo.pos = 100;                     /* 永远满偏：最坏情况 */

    for (uint32_t i = 1U; i <= 4000U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
        m = Map_Get();
        assert(fabsf(m->cp_fix) <= 4.001f);
        if (m->cp_fix > peak) {
            peak = m->cp_fix;
        }
        /* 急弯（地图自己 |steer_ff| > 5）里纠偏不许抢转向 —— 也就是
         * 最终 steer 绝不能和地图的弯反号（用户："左转到一半莫名右转一下"）。
         * 连续两拍都 >5 才算急弯，避开 cp_fix/steer 的采样滞后。 */
        if ((absf_prev > 5.0f) && (fabsf(m->steer_ff) > 5.0f)) {
            assert((m->steer * m->steer_ff) > -0.01f);
        }
        absf_prev = fabsf(m->steer_ff);
        if (Map_IsRunning() == 0U) {
            break;
        }
        last_wp = m->wp;
    }
    assert(last_wp > 100U);              /* 确实跑过大半圈，不是原地没动 */
    assert(peak > 3.9f);                 /* 真出过力，但被上限压住了 */
    puts("PASS: cp_fix never exceeds +/-4.0 counts even with pos saturated");
}

/* 两个 2026-11-25 用户要求的回归：
 *
 * ① 【动作锁存】在相切点/辅助区里开始的纠偏，车开出那个区段也要做完。
 *    以前是每拍按当前区段重新判断，一离开触发区就归零 ——
 *    用户："在纠偏点执行的动作，过了这一点即使没做完也不做了？"
 *
 * ② 【弯道里丢线必须能搜索】纯弯道（ZB=2、不在相切点窗口、不是辅助区）
 *    以前 corr_zone=0，丢线后一脚舵都不打（日志 WP=91 BL=5991 SW=711：
 *    全白 6 秒，搜索只开始了 0.7 秒）。 */
static void test_latch_and_corner_search(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_speed_min = 3.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.05f;
    g_params.map_kpos_d = 0.0f;
    g_params.map_khd = 0.0f;
    g_params.map_kyaw = 0.0f;
    g_params.map_kff = 0.0f;             /* 隔离地图前馈，只看纠偏 */
    g_params.map_dif = 2.5f;
    g_params.map_cpk = 0.05f;

    /* ---------- ① 锁存：在相切点窗口(WP314)开始，开到窗口外(WP330)还要继续 ---------- */
    Map_Init();
    Map_SetTrack(0U);
    Map_SetPose(1126, 1749, -90.0f);      /* WP=314，kFullCp 的相切点（路径朝 -y） */
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.lost = 0U;
    photo.pos = 100;                      /* 偏到最外侧：一定要纠 */
    t = 0U;
    for (uint32_t i = 0; i < 40U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->cp_win == 1U);              /* 确认在窗口里触发了 */
    assert(m->cp_fix > 1.0f);

    /* 把位姿挪到窗口外（WP=330，纯弯道、不在任何纠偏区） */
    Map_SetPose(1647, 1715, 90.0f);       /* WP=330，路径朝 +y */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    m = Map_Get();
    assert(m->wp > 325U);                 /* 确实出窗口了 */
    assert(m->cp_fix > 1.0f);             /* 但动作还在做 —— 锁存生效 */

    /* 偏差回到死区 → 动作算做完，交回地图 */
    photo.pos = 0;
    for (uint32_t i = 0; i < 3U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    nearf(m->cp_fix, 0.0f);

    /* ---------- ② 纯弯道（不在用户指定片段里）丢线【不】启动搜索 ----------
     * 2026-11-25 用户要求恢复："只有我规定的一些片段是闭环段"。
     * 之前在弯道里也开搜（提交 3fb2190），实测"第一个十字环线就出现错误的
     * 纠偏、车没法正常跑"，已经改回去。 */
    Map_Init();
    Map_SetTrack(0U);
    /* WP=294：纯弯道（bits=2），不在辅助区、也不在任何相切点窗口里。
     * 这一段的路径朝 -x，所以位姿朝向给 180°。 */
    Map_SetPose(1827, 2397, 180.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.lost = 0U;
    photo.pos = 100;
    for (uint32_t i = 0U; i < 80U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    photo.lost = 1U;
    enc.speed_l = 5;
    enc.speed_r = 5;
    for (uint32_t i = 0U; i < 30U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->assist == 0U);
    assert((m->zbits & 4U) == 0U);        /* 不在辅助区 */
    assert((m->zbits & 2U) != 0U);        /* 确实在弯道 */
    assert(m->search_dir == 0);           /* 但这里不归它管：不搜索 */
    puts("PASS: correction latch outlives its zone; pure corners stay open loop");
}

/* 顺时针跑（SRV=1）时，离线表必须用【正序下标】查。
 *
 * 老 bug：顺时针时 s_st.wp 是倒序空间的下标，直接当数组下标查
 * kFullBits / kFullOpenFix / kFullCp，查到的是赛道上镜像位置的点。
 *
 * WP43 在拉直段（M03~M07，bit0），正序表里全白纠偏方向是 -1（左）。
 * 车头朝反方向摆过去 → s_rev=1 → 同一个物理位置仍然要判成拉直段，
 * 而且纠偏方向要取反（+1 右，因为车的左右反了）。 */
static void test_reversed_zone_lookup(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_speed_min = 3.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.05f;
    g_params.map_kpos_d = 0.0f;
    g_params.map_khd = 0.0f;
    g_params.map_kyaw = 0.0f;
    g_params.map_kff = 0.0f;
    g_params.map_dif = 2.5f;
    g_params.map_cpk = 0.05f;

    Map_Init();
    Map_SetTrack(0U);
    /* WP43 (63,1035)，正序该段朝 -y；反着跑就把车头转成 +y */
    Map_SetPose(63, 1035, 90.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.lost = 0U;
    photo.pos = 0;
    t = 0U;
    for (uint32_t i = 0; i < 10U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->rev == 1U);                 /* 确认是反着跑 */
    assert((m->zbits & 1U) != 0U);        /* 仍然是拉直段，不是镜像位置的弯道 */
    assert((m->zbits & 2U) == 0U);

    /* 全白：拉直段既不纠偏也不搜索（规则纠偏已停用） */
    photo.lost = 1U;
    for (uint32_t i = 0; i < 30U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->rev == 1U);
    assert((m->zbits & 1U) != 0U);        /* 仍然是拉直段 */
    nearf(m->cp_fix, 0.0f);               /* 拉直段保持纯开环 */
    assert(m->search_dir == 0);
    puts("PASS: reversed (SRV=1) runs index the offline tables with the forward index");
}

/* 伪丢线的位置外推（2026-11-25 用户要求，方案 B：最近帧趋势）。
 *
 * 上一帧 pos=50（内侧探头），趋势是往正方向走 → 带子下一步只可能在
 * pos 和 pos+一个探头间距之间 → 外推值应该是 50+25=75，且被夹住不再增长。
 * 全程不许判丢线、不许触发搜索。 */
static void test_false_lost_extrapolate(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t = 0U;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.05f;
    g_params.map_kpos_d = 0.0f;
    g_params.map_khd = 0.0f;
    g_params.map_kyaw = 0.0f;
    g_params.map_kff = 0.0f;

    Map_Init();
    Map_ClearPath();
    for (int16_t i = 0; i <= 60; ++i) {
        assert(Map_AddPoint((int16_t)(i * 100), 0) == 1U);
    }
    Map_SetPose(0, 0, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    /* 先跑斜坡，线在正中（趋势 = 0） */
    photo.lost = 0U;
    photo.pos = 0;
    for (uint32_t i = 1U; i <= 80U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    /* 连续两拍往正方向走（0 → 25 → 50），建立趋势 */
    photo.pos = 25;
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    photo.pos = 50;
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);

    /* 全白：伪丢线，位置由趋势外推 */
    photo.lost = 1U;
    enc.speed_l = 10;
    enc.speed_r = 10;
    for (uint32_t i = 0U; i < 20U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->pos_meas > 60.0f);         /* 已经越过最后一帧 50 */
    assert(m->pos_meas < 80.0f);         /* 但被夹在 50+25 以内 */
    nearf(m->lost_mm, 0.0f);             /* 伪丢线不判丢线、不降速停机 */
    assert(m->speed > 5.0f);
    assert(m->steer < 7.9f);             /* 没有切给 ±8 的搜索 */
    assert(m->steer > 2.0f);             /* 但按外推值在出力（0.05×~75） */
    puts("PASS: false lost line extrapolates from the recent trend and never searches");
}

/* 丢线降速不该把转向能力一起砍掉。
 * 实测 2026-11-25：车一丢线速度降到 0.55×6=3.3，差速限幅跟着从 10.8 掉到
 * 5.9，于是"丢线→降速→更转不过来→继续丢线"死循环。
 * 这里把 M_DIF 调到 0.5 让限幅成为约束：
 *   按降速前(6.0)算 -> 上限 3.0；按降速后(3.3)算 -> 上限 1.65。
 */
static void test_hybrid_steer_cap(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_speed_min = 3.0f;
    g_params.map_ld_mm = 180.0f;
    g_params.map_kpos = 0.15f;
    g_params.map_khd = 0.15f;
    g_params.map_kyaw = 0.0f;
    g_params.map_kff = 1.0f;
    g_params.map_dif = 1.8f;

    Map_Init();
    Map_ClearPath();
    for (int16_t i = 0; i <= 30; ++i) {
        assert(Map_AddPoint((int16_t)(i * 100), 0) == 1U);
    }
    Map_SetPose(500, 0, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.lost = 0U;
    photo.pos = 0;
    for (uint32_t i = 1U; i <= 80U; ++i) {
        Map_Step(&photo, &enc, 0.0f, i * 10U);
    }

    /* 丢线 -> 降速到 0.55×6 = 3.3。
     * 最后一帧必须是 ±100 才算真丢线（否则按伪丢线处理，不降速）。 */
    photo.pos = 100;
    Map_Step(&photo, &enc, 0.0f, 810U);
    photo.lost = 1U;
    enc.speed_l = 10;
    enc.speed_r = 10;
    t = 800U;
    for (uint32_t i = 0U; i < 80U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->speed < 3.6f);

    /* 位姿故意横向偏出 200mm 逼出满舵，M_DIF 压到 0.5 让限幅成为约束 */
    g_params.map_dif = 0.5f;
    Map_SetPose(1000, 200, 0.0f);
    /* κ 有一阶低通（alpha=0.25），要给几拍才建立起来 */
    for (uint32_t i = 0U; i < 20U; ++i) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->steer > 2.0f);      /* 上限 3.0（降速前）而不是 1.65（降速后） */
    assert(m->steer < 3.2f);
    puts("PASS: lost-line speed derate keeps full steering authority");
}

/* 跑完一圈后重新摆位，不许"下一拍就又判跑完"。
 * 2026-11-25 实车 bug：Map_SetPose 只清了 finished、没清 s_armed，
 * 于是点完地图（MPOS）下一拍立刻又置 FIN=1，发车永远报
 * "ERR map finished"。 */
static void test_map_rearm_after_finish(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_ld_mm = 180.0f;

    /* 用一个小闭环：36 段圆，R=500 */
    {
        const float pi = 3.14159265f;
        Map_Init();
        Map_ClearPath();
        for (int i = 0; i <= 36; ++i) {
            float a = (2.0f * pi * (float)i) / 36.0f;
            assert(Map_AddPoint((int16_t)(500.0f * cosf(a)),
                                (int16_t)(500.0f * sinf(a))) == 1U);
        }
    }
    Map_SetPose(500, 0, 90.0f);
    Map_SetMode(MAP_OPEN);
    assert(Map_RunStart() == 0U);

    /* 跑足够远再绕回来，直到判完成 */
    enc.speed_l = 5;
    enc.speed_r = 5;
    for (uint32_t i = 1U; i <= 900U; ++i) {
        Map_Step(&photo, &enc, 57.29578f, i * 10U);
        if (Map_Get()->finished != 0U) {
            break;
        }
    }
    m = Map_Get();
    assert(m->finished == 1U);
    assert(Map_RunStart() == 3U);          /* 走完后再发车必须被拒 */

    /* 点地图重新摆位 -> finished 必须清掉，而且【下一拍不许再置位】 */
    Map_SetPose(500, 0, 90.0f);
    assert(Map_Get()->finished == 0U);
    enc.speed_l = 0;
    enc.speed_r = 0;
    for (uint32_t i = 1U; i <= 5U; ++i) {
        Map_Step(&photo, &enc, 0.0f, 20000U + (i * 10U));
        assert(Map_Get()->finished == 0U);   /* ← 关键：老代码这里会立刻又变 1 */
    }
    assert(Map_RunStart() == 0U);            /* 现在可以正常发车了 */
    puts("PASS: MPOS after a finished lap really clears FIN (re-arm)");
}

/* 地标对齐：光电看到 Y 口/十字的那一刻，车其实正踩在那个坐标上。
 * 地图要是以为车还在前面 200mm，那 200mm 就是里程算错的量 —— 直接拉过去。
 * 测试路径穿过真实的 J1(1414,2134) 与 J2(2566,1510)。 */
/* 地标识别的前置资格（2026-11-25 用户要求）：
 * 只有"上一段直道确实在正中的线上跑稳过"才允许用地标拽位姿。
 * 这里模拟一段 00100 居中行驶，把资格攒够。 */
static void arm_landmarks(PhotoState *photo, EncoderState *enc, uint32_t *t)
{
    photo->lost = 0U;
    photo->pos = 0;
    photo->mask = 0x04U;                 /* 00100：线正中对准 */
    for (uint32_t i = 0U; i < 40U; ++i) {  /* 400ms > MAP_LM_ARM_MS(300ms) */
        *t += 10U;
        Map_Step(photo, enc, 0.0f, *t);
    }
}

/* 角点特征分类：同一种"五路压到几路"对应不同地标类型。
 * 这是 2026-11-25 新增的 120° 折返 / 直角 识别，只测分类，
 * 真要去拽位姿还需要位姿确实落在对应地标 250mm 内（见固件）。 */
static void test_landmark_classification(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t = 0U;

    Param_Init();
    Map_Init();
    Map_ClearPath();
    assert(Map_AddPoint(0, 0) == 1U);
    assert(Map_AddPoint(2000, 0) == 1U);
    Map_SetPose(200, 0, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);

    photo.lost = 0U;
    photo.pos = 0;

    photo.mask = 0x0FU;                  /* 01111：4 路 = 十字 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    assert(Map_Get()->lm_kind == 1U);

    photo.mask = 0x05U;                  /* 00101：两段线中间有洞 = Y 口 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    assert(Map_Get()->lm_kind == 2U);

    photo.mask = 0x07U;                  /* 11100：外侧 3 路 = 直角 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    assert(Map_Get()->lm_kind == 4U);

    photo.mask = 0x18U;                  /* 00011：另一侧的直角 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    assert(Map_Get()->lm_kind == 4U);

    photo.mask = 0x06U;                  /* 01100：中间两路 = 120° 折返 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    assert(Map_Get()->lm_kind == 3U);

    photo.mask = 0x04U;                  /* 00100：正常正中循迹，不是地标 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    assert(Map_Get()->lm_kind == 0U);

    /* 单路偏出（01000）刻意不收：正常循迹时最常见的读数之一，
     * 收进来会让 21 个角点成天误触发。 */
    photo.mask = 0x02U;
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    m = Map_Get();
    assert(m->lm_kind == 0U);
    puts("PASS: landmark masks split cross / Y / 120deg / right angle");
}

static void test_map_landmark_fix(void)
{
    PhotoState photo = {0};
    EncoderState enc = {0};
    const MapStatus *m;
    uint32_t t = 0U;

    Param_Init();
    g_params.map_cpm = 1.0f;
    g_params.map_oscale = 1.0f;
    g_params.map_speed = 6.0f;
    g_params.map_kpos = 0.0f;        /* 只测地标，光电不参与转向 */
    g_params.map_kpose = 0.0f;
    g_params.map_khd = 0.0f;

    Map_Init();
    Map_ClearPath();
    assert(Map_AddPoint(1414, 2134) == 1U);   /* J1：十字 */
    assert(Map_AddPoint(2566, 2134) == 1U);
    assert(Map_AddPoint(2566, 1510) == 1U);   /* J2：Y 口 */
    assert(Map_AddPoint(1414, 1510) == 1U);
    assert(Map_AddPoint(1414, 2134) == 1U);   /* 闭环 */

    /* ① 十字：车在 J1 后面 200mm，位姿必须被拉回 J1 */
    Map_SetPose(1614, 2134, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);
    /* 先沿正中线跑稳 400ms，攒够"跑正了"的资格 */
    arm_landmarks(&photo, &enc, &t);
    assert(Map_Get()->lm_armed == 1U);
    photo.mask = 0x0FU;              /* 11110：4 路全压 = 十字 */
    /* 单帧不算数：第一拍只累计去抖计数 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    m = Map_Get();
    nearf(m->x_mm, 1614.0f);
    /* 第二拍才允许对齐 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    m = Map_Get();
    assert(m->lm_fix > 150.0f && m->lm_fix < 250.0f);
    assert(m->x_mm > 1380.0f && m->x_mm < 1450.0f);
    assert(m->y_mm > 2100.0f && m->y_mm < 2170.0f);

    /* ② 位图一直不变：一次特征只校正一次，不许反复拽 */
    {
        float x_before = m->x_mm;

        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
        m = Map_Get();
        nearf(m->x_mm, x_before);
    }

    /* ③ Y 口：车在 J2 后面 200mm（沿 -X 行驶），必须拉回 J2 */
    Map_Init();
    Map_ClearPath();
    assert(Map_AddPoint(1414, 2134) == 1U);
    assert(Map_AddPoint(2566, 2134) == 1U);
    assert(Map_AddPoint(2566, 1510) == 1U);
    assert(Map_AddPoint(1414, 1510) == 1U);
    assert(Map_AddPoint(1414, 2134) == 1U);
    Map_SetPose(2366, 1510, 180.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);
    arm_landmarks(&photo, &enc, &t);
    photo.mask = 0x05U;              /* 01100 反过来：两段线、中间有洞 = Y 口 */
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    m = Map_Get();
    assert(m->lm_fix > 150.0f && m->lm_fix < 250.0f);
    assert(m->x_mm > 2530.0f && m->x_mm < 2600.0f);

    /* ④ 离 J1/J2 太远时必须当误检：车放在 J1 下面 900mm 的边上，
     * 哪怕位图一模一样也不许拽位姿。 */
    Map_Init();
    Map_ClearPath();
    assert(Map_AddPoint(1414, 2134) == 1U);   /* J1 */
    assert(Map_AddPoint(2566, 2134) == 1U);
    assert(Map_AddPoint(2566, 1510) == 1U);
    assert(Map_AddPoint(1414, 1510) == 1U);
    assert(Map_AddPoint(1414, 2134) == 1U);
    Map_SetPose(1414, 1650, 270.0f);          /* 左侧边靠下：离 J1 约 484mm */
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);
    arm_landmarks(&photo, &enc, &t);
    photo.mask = 0x0FU;
    for (uint32_t k = 1U; k <= 6U; ++k) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    nearf(m->x_mm, 1414.0f);
    nearf(m->y_mm, 1650.0f);
    nearf(m->lm_fix, 0.0f);

    /* ④' 没跑正就不许认：同样的十字位图，但车一直没在正中跑过，
     * 位姿必须一动不动。这是 2026-11-25 用户要求的那个前提。 */
    Map_Init();
    Map_ClearPath();
    assert(Map_AddPoint(1414, 2134) == 1U);
    assert(Map_AddPoint(2566, 2134) == 1U);
    assert(Map_AddPoint(2566, 1510) == 1U);
    assert(Map_AddPoint(1414, 1510) == 1U);
    assert(Map_AddPoint(1414, 2134) == 1U);
    Map_SetPose(1614, 2134, 0.0f);
    Map_SetMode(MAP_HYBRID);
    assert(Map_RunStart() == 0U);
    photo.lost = 0U;
    photo.pos = 60;                  /* 线一直偏着 = 没跑正 */
    photo.mask = 0x0FU;
    for (uint32_t k = 1U; k <= 30U; ++k) {
        t += 10U;
        Map_Step(&photo, &enc, 0.0f, t);
    }
    m = Map_Get();
    assert(m->lm_armed == 0U);
    nearf(m->x_mm, 1614.0f);
    nearf(m->lm_fix, 0.0f);

    /* ⑤ 关闭地图模式时地标不许动位姿 */
    photo.pos = 0;
    Map_SetMode(MAP_OFF);
    Map_SetPose(2366, 1510, 180.0f);
    t += 10U;
    Map_Step(&photo, &enc, 0.0f, t);
    m = Map_Get();
    nearf(m->x_mm, 2366.0f);
    puts("PASS: landmark resync needs a straight-line run first (cross / Y / 4x)");
}

static void test_telemetry_format(void)
{
    char buffer[96];
    const char expected[] = "LP EDGE=1e-06 X=0F N=-42 U=123 G=0.0001 F=-0.125\r\n";
    assert(Telemetry_Format(buffer, sizeof(buffer),
                            "LP %s=%.4g X=%02X N=%ld U=%lu G=%.6g F=%.3f\r\n",
                            "EDGE", 0.000001, 15U, -42L, 123UL, 0.0001, -0.125)
           == (int)strlen(expected));
    assert(strcmp(buffer, expected) == 0);
    assert(Telemetry_Format(buffer, sizeof(buffer), "CE=%u CB=%08lX CT=%lu", 5U, 0x0508001CUL, 10050UL) == 25);
    assert(strcmp(buffer, "CE=5 CB=0508001C CT=10050") == 0);
    assert(Telemetry_Format(buffer, 4U, "%.0f %.0f %.1f", 1.5, 2.5, 9.99) == 8);
    assert(strcmp(buffer, "2 2") == 0);
    puts("PASS: telemetry number formats, rounding and bounded output");
}

static uint8_t mode3_frame(uint8_t mask, float *x, float *y, float *heading, uint32_t *t)
{
    PhotoState photo = {.mask = mask, .lost = (mask == 0U)};
    int sum = 0;
    for (uint8_t i = 0U; i < 5U; ++i) {
        if ((mask & (1U << i)) != 0U) {
            ++photo.active;
            sum += (int)i - 2;
        }
    }
    if (photo.active) photo.pos = (int16_t)(sum * 50 / photo.active);
    *t += 10U;
    return Mode3_Step(&photo, x, y, heading, 0, 0, 0, 10U, *t);
}

static void test_segmented_corner_transitions(void)
{
    const struct {
        uint8_t split;
        uint8_t corner;
        uint8_t intermediate;
        int8_t side;
    } sequences[] = {
        {0x05U, 0x03U, 0, -1},       /* 00101 -> 00011 -> 00000 */
        {0x14U, 0x18U, 0, 1},        /* Mirror */
        {0, 0x07U, 0x08U, -1},      /* 00111 -> 01000 -> 00000 */
        {0, 0x0FU, 0x08U, -1},
        {0x05U, 0x03U, 0x08U, -1},
        {0x14U, 0x18U, 0x02U, 1},
        {0x11U, 0x07U, 0, -1},       /* Symmetric split waits for the corner direction. */
        {0, 0x18U, 0, 1},           /* 11000 -> 00000 */
        {0, 0x03U, 0, -1},          /* 00011 -> 00000 */
    };
    Mode3_Defaults();
    float x = 1280.0f, y = 1196.0f, heading = -1.0f;
    uint32_t t = 1000U;
    const Mode3Status *m = Mode3_Get();
    for (unsigned i = 0; i < sizeof(sequences) / sizeof(sequences[0]); ++i) {
        assert(Mode3_Start(105U, x, y, 0U));
        if (sequences[i].split) mode3_frame(sequences[i].split, &x, &y, &heading, &t);
        mode3_frame(sequences[i].corner, &x, &y, &heading, &t);
        if (sequences[i].intermediate) mode3_frame(sequences[i].intermediate, &x, &y, &heading, &t);
        mode3_frame(0U, &x, &y, &heading, &t);
        assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == sequences[i].side);
        assert(m->candidate_exit == MODE3_CAND_CONFIRMED);
    }

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x18U, &x, &y, &heading, &t);
    mode3_frame(0x10U, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_SEARCH_BACK && m->corner == 0U && m->side == 1);
    assert(m->candidate_exit == MODE3_CAND_OUTER && m->candidate_bits == 0x18100018U);
    nearf(m->speed, -g_mode3.O3_LBACK);
    nearf(m->steer, 0.0f);
    t += (uint32_t)g_mode3.O3_LBMS - 20U;
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_SEARCH_BACK);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_SEARCH && m->speed == 0.0f);
    nearf(m->steer, g_mode3.O3_SPWM);
    mode3_frame(0x04U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_LINE && m->corner == 0U);
    nearf(m->steer, 0.0f);

    for (unsigned use_center = 0; use_center < 2U; ++use_center) {
        assert(Mode3_Start(105U, x, y, 0U));
        mode3_frame(0x03U, &x, &y, &heading, &t);
        if (use_center) mode3_frame(0x04U, &x, &y, &heading, &t);
        for (unsigned i = 0; i < (use_center ? 33U : 34U); ++i) {
            mode3_frame(0x01U, &x, &y, &heading, &t);
        }
        mode3_frame(0U, &x, &y, &heading, &t);
        assert(m->phase == MODE3_SEARCH_BACK && m->corner == 0U && m->side == -1);
        assert(m->candidate_exit == MODE3_CAND_OUTER && m->candidate_ms == 350U);
        assert(m->candidate_bits == (use_center ? 0x03010007U : 0x03010003U));
        nearf(m->speed, -g_mode3.O3_LBACK);
    }

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x18U, &x, &y, &heading, &t);
    mode3_frame(0x10U, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    t += (uint32_t)g_mode3.O3_LBMS - 10U;
    mode3_frame(0U, &x, &y, &heading, &t);
    heading -= g_mode3.O3_SANGLE + 1.0f;
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_TURN && m->corner == 120U && m->side == 1);
    nearf(m->steer, g_mode3.O312_PWM);
    heading = -1.0f;

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x18U, &x, &y, &heading, &t);
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0x10U, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == 1);

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x05U, &x, &y, &heading, &t);
    mode3_frame(0x03U, &x, &y, &heading, &t);
    mode3_frame(0x01U, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == -1);
    assert(m->candidate_exit == MODE3_CAND_CONFIRMED && m->candidate_bits == 0x05010007U);

    assert(Mode3_Start(105U, x, y, 0U));
    for (unsigned i = 0; i < 6; ++i) mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == 1);

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0x1EU, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == 1);

    for (unsigned frames = 3; frames <= 4; ++frames) {
        assert(Mode3_Start(105U, x, y, 0U));
        mode3_frame(0x1CU, &x, &y, &heading, &t);
        for (unsigned i = 0; i < frames; ++i) mode3_frame(0x08U, &x, &y, &heading, &t);
        mode3_frame(0U, &x, &y, &heading, &t);
        assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == 1);
    }

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0x08U, &x, &y, &heading, &t);
    mode3_frame(0x02U, &x, &y, &heading, &t);
    for (unsigned i = 0; i < 1001; ++i) mode3_frame(0x04U, &x, &y, &heading, &t);
    mode3_frame(0x06U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_CANDIDATE);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == 1);
    assert(m->candidate_exit == MODE3_CAND_CONFIRMED && m->candidate_ms > 10000U);

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x05U, &x, &y, &heading, &t);
    for (unsigned i = 0; i < 4; ++i) mode3_frame(0x04U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_LINE && m->corner == 0U && m->candidate_exit == MODE3_CAND_CENTER);

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0x02U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_CANDIDATE);
    mode3_frame(0x01U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_LINE && m->candidate_exit == MODE3_CAND_CROSS);

    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x14U, &x, &y, &heading, &t);
    for (unsigned i = 0; i < 28; ++i) mode3_frame(0x08U, &x, &y, &heading, &t);
    assert(m->phase == MODE3_LINE && m->candidate_exit == MODE3_CAND_TIMEOUT);
    puts("PASS: segmented 90-degree evidence survives intermediate masks and elapsed time, cross wins");
}

static void test_mode3_straight_offset_speed(void)
{
    Mode3_Defaults();
    g_mode3.O3_SPEED = 2.0f;
    g_mode3.O3_UP = 0.25f;
    float x = 1100.0f, y = 1200.0f, hd = -1.0f;
    uint32_t t = 1000U;
    assert(Mode3_Start(105U, x, y, 0U));
    const Mode3Status *m = Mode3_Get();
    for (unsigned i = 0; i < 8; ++i) mode3_frame(4U, &x, &y, &hd, &t);
    nearf(m->speed, 2.0f);
    mode3_frame(2U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_LINE);
    nearf(m->speed, 1.0f);
    mode3_frame(4U, &x, &y, &hd, &t);
    nearf(m->speed, 1.25f);
    g_mode3.O3_OFFSPD = 0.7f;
    mode3_frame(12U, &x, &y, &hd, &t);
    nearf(m->speed, 1.4f);
    mode3_frame(7U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_CANDIDATE);
    nearf(m->speed, g_mode3.O3_CSPD);

    Param_Init();
    Map_Init();
    Map_SetPose(2699, 2413, 169.8f);
    Map_SetMode(MAP_SEGMENTED);
    g_mode3.O3_OFFSPD = 0.5f;
    assert(Map_RunStart() == 0U);
    assert(!Mode3_IsOptical());
    const EncoderState enc = {0};
    PhotoState photo = {.mask = 4U, .active = 1U};
    for (unsigned i = 0; i < 100; ++i) Map_Step(&photo, &enc, 0.0f, t += 10U);
    assert(Map_Get()->zone == 0U);
    nearf(Map_Get()->speed, g_mode3.H3_SPEED);
    photo = (PhotoState){.mask = 8U, .active = 1U, .pos = 50};
    for (unsigned i = 0; i < 40; ++i) Map_Step(&photo, &enc, 0.0f, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_SPEED * 0.5f);
    nearf(Map_CenterTurnPwm(), 0.0f);

    PhotoState centered = {.mask = 4U, .active = 1U};
    for (unsigned ms = 0; ms < 300U; ms += 10U) {
        Map_Step(&centered, &enc, 0.0f, t += 10U);
        nearf(Map_Get()->speed, g_mode3.H3_SPEED * 0.5f);
        nearf(Map_CenterTurnPwm(), g_mode3.H3_CTPWM);
    }
    Map_Step(&centered, &enc, 0.0f, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_SPEED * 0.5f + g_mode3.H3_UP);
    nearf(Map_CenterTurnPwm(), 0.0f);

    const PhotoState lost = {.lost = 1U};
    Map_Step(&photo, &enc, 0.0f, t += 10U);
    Map_Step(&lost, &enc, 0.0f, t += 10U);
    float speed = Map_Get()->speed;
    Map_Step(&centered, &enc, 0.0f, t += 10U);
    nearf(Map_Get()->speed, speed + g_mode3.H3_UP);
    nearf(Map_CenterTurnPwm(), 0.0f);

    g_mode3.H3_CTHOLD = 0.0f;
    Map_Step(&photo, &enc, 0.0f, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_SPEED * 0.5f);
    Map_Step(&centered, &enc, 0.0f, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_SPEED * 0.5f + g_mode3.H3_UP);
    nearf(Map_CenterTurnPwm(), 0.0f);
    puts("PASS: mode 3 straight speed caps and hybrid center hold expiry, loss and disable");
}

static void test_mode3_center_heading(void)
{
    Mode3_Defaults();
    g_mode3.O3_HKP = 0.1f;
    float x = 1100.0f, y = 1200.0f, hd = 9.0f;
    uint32_t t = 1000U;
    assert(Mode3_Start(105U, x, y, 0U));
    const Mode3Status *m = Mode3_Get();
    mode3_frame(4U, &x, &y, &hd, &t);
    nearf(m->steer, 1.0f);
    nearf(hd, 9.0f);

    hd = -11.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    nearf(m->steer, -1.0f);

    hd = 9.0f;
    g_mode3.O3_KP = 0.04f;
    mode3_frame(2U, &x, &y, &hd, &t);
    nearf(m->steer, -2.0f);

    g_mode3.O3_DIFF = 0.5f;
    mode3_frame(4U, &x, &y, &hd, &t);
    nearf(m->steer, 0.5f);

    y = 1270.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    nearf(m->steer, 0.0f);
    nearf(hd, 8.85f);

    y = 1200.0f;
    hd = 9.0f;
    g_mode3.O3_HKP = 0.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    nearf(m->steer, 0.0f);
    nearf(hd, 8.85f);
    puts("PASS: MODE 3 center heading direction, steering limits and disabled fallback");
}

static void test_segmented_turns(void)
{
    Mode3_Defaults();
    g_mode3.O390_ANG = 90.0f;
    float x = 1309.0f, y = 1196.0f, hd = -1.0f;
    uint32_t t = 1000U;
    assert(Mode3_Start(105U, x - 30.0f, y, 0U));
    const Mode3Status *m = Mode3_Get();
    uint8_t start_seg = m->segment;
    mode3_frame(0x1CU, &x, &y, &hd, &t);
    assert(m->phase == MODE3_CANDIDATE);
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_BACK && m->corner == 90U && m->side == 1);
    nearf(m->speed, -g_mode3.O390_BACK);
    nearf(m->steer, 0.0f);
    mode3_frame(0x07U, &x, &y, &hd, &t);
    mode3_frame(0x10U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_BACK && m->side == 1);
    mode3_frame(0x1EU, &x, &y, &hd, &t);
    assert(m->phase == MODE3_TURN && m->corner == 90U && m->side == 1 && m->speed == 0);
    nearf(m->steer, g_mode3.O390_PWM);
    assert(m->phase == MODE3_TURN && Mode3_TakeSpeedReset() && !Mode3_TakeSpeedReset());
    hd = -60.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_TURN && m->steer > 0 && m->speed < m->steer / 2);
    /* The physical M15 corner is (1309, 1196). Apply its correction only
     * after the completed turn has been confirmed. */
    x = 1269.0f;
    g_mode3.P3_LAT = 0.0f;
    hd = -90.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    nearf(x, 1269.0f);
    hd = -111.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_TRIM && m->speed == 0.0f);
    nearf(m->steer, -g_mode3.O390_PWM * 0.5f);
    nearf(x, 1269.0f);
    hd = -91.0f;
    const PhotoState centered = {.mask = 4U, .active = 1U};
    t += 10U;
    Mode3_Step(&centered, &x, &y, &hd, 20.0f, 0, 0, 10U, t);
    assert(m->phase == MODE3_TRIM && m->steer == 0.0f && m->speed == 0.0f);
    mode3_frame(4U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_LINE && m->segment == start_seg + 1U);
    nearf(x, 1295.0f);

    x = 1600.0f; y = 130.0f; hd = 38.0f;
    assert(Mode3_Start(147U, x, y, 0U));
    mode3_frame(0x10U, &x, &y, &hd, &t);
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_SEARCH_BACK);
    t += (uint32_t)g_mode3.O3_LBMS - 10U;
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_SEARCH && m->corner == 0U && m->side == 1);
    hd -= g_mode3.O3_SANGLE + 1.0f;
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_TURN && m->corner == 120U);
    nearf(m->steer, g_mode3.O312_PWM);
    hd -= g_mode3.O312_ANG;
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_RECOVER && m->speed == 0.0f && m->steer == 0.0f);

    x = 1436.0f; y = 0.0f; hd = -40.0f;
    assert(Mode3_Start(143U, x - 10.0f, y + 8.0f, 0U));
    mode3_frame(1U, &x, &y, &hd, &t);
    mode3_frame(0U, &x, &y, &hd, &t);
    t += (uint32_t)g_mode3.O3_LBMS - 10U;
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_SEARCH && m->speed == 0.0f);
    nearf(m->steer, -g_mode3.O3_SPWM);
    hd += 26.0f;
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_TURN && m->corner == 120U && m->side == -1);
    mode3_frame(0U, &x, &y, &hd, &t);
    hd += 10.0f;
    mode3_frame(8U, &x, &y, &hd, &t);
    assert(m->phase == MODE3_LINE && m->steer == 0.0f);

    const uint8_t normal_lines[] = {2U, 4U, 8U, 6U, 12U};
    for (unsigned i = 0; i < sizeof(normal_lines); ++i) {
        assert(Mode3_Start(105U, 1280.0f, 1196.0f, 0U));
        x = 1280.0f; y = 1196.0f; hd = -1.0f;
        mode3_frame(0x03U, &x, &y, &hd, &t);
        mode3_frame(0U, &x, &y, &hd, &t);
        assert(m->phase == MODE3_BACK && m->speed < 0.0f);
        assert(Mode3_TakeSpeedReset());
        mode3_frame(normal_lines[i], &x, &y, &hd, &t);
        assert(m->phase == MODE3_LINE && m->corner == 0U && m->reason == MODE3_BACK_FALSE);
        nearf(m->speed, g_mode3.O3_UP);
        assert(Mode3_TakeSpeedReset());
    }
    puts("PASS: segmented corner evidence, independent pivot and anchored leg advance");
}

static void test_segmented_handoff(void)
{
    Mode3_Defaults();
    uint32_t t = 1000U;
    float hd = 179.0f, x = 2660.0f, y = 549.0f;
    assert(!Mode3_Start(MODE3_M27_M28_MID_WP, 2620.0f, 550.0f, 0U));
    assert(Mode3_Start(MODE3_M27_M28_MID_WP, 2640.0f, 550.0f, 0U));
    assert(Mode3_Start(MODE3_M27_M28_MID_WP - 1U, x, y, 0U));
    const Mode3Status *m = Mode3_Get();
    assert(m->segment == 26U);
    for (unsigned i = 0; i < 9; ++i) {
        assert(!mode3_frame(4U, &x, &y, &hd, &t));
    }
    assert(m->stable_ms >= g_mode3.P3_HOLD);
    x = 2628.0f; y = 550.0f;
    assert(!mode3_frame(4U, &x, &y, &hd, &t));
    assert(m->to_handoff > 0.0f);
    x = 2626.0f;
    assert(mode3_frame(4U, &x, &y, &hd, &t));
    assert(!Mode3_IsOptical());

    x = 2660.0f; y = 549.0f; hd = 145.0f;
    assert(Mode3_Start(MODE3_M27_M28_MID_WP - 1U, x, y, 0U));
    x = 2626.0f; y = 550.0f;
    g_mode3.P3_WAIT = 100.0f;
    for (unsigned i = 0; i < 12; ++i) assert(!mode3_frame(4U, &x, &y, &hd, &t));
    assert(m->phase == MODE3_HOLD && m->reason == 2U && m->speed == 0.0f);

    const float old_scale = g_params.map_oscale;
    const float old_optical_base = Line_GetParams()->speed_base;
    Map_Init();
    Map_SetMode(MAP_SEGMENTED);
    PhotoState photo = {.mask = 4U, .active = 1U};
    EncoderState enc = {0};
    Map_SetPose(723, 2016, -139.0f);
    Map_Step(&photo, &enc, 0, t += 10U);
    assert(Map_RunStart() == 0 && !Mode3_IsOptical());
    for (unsigned i = 0; i < 100; ++i) Map_Step(&photo, &enc, 0, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_SPEED);
    Map_RunStop();

    Map_SetPose(660, 1962, -139.0f);
    Map_Step(&photo, &enc, 0, t += 10U);
    assert(Map_RunStart() == 0 && !Mode3_IsOptical());
    for (unsigned i = 0; i < 100; ++i) Map_Step(&photo, &enc, 0, t += 10U);
    assert(Map_Get()->speed > g_mode3.H3_PRESPD && Map_Get()->speed < g_mode3.H3_SPEED);
    Map_RunStop();

    Map_SetPose(412, 1747, -139.0f);
    Map_Step(&photo, &enc, 0, t += 10U);
    assert(Map_RunStart() == 0 && !Mode3_IsOptical());
    for (unsigned i = 0; i < 100; ++i) Map_Step(&photo, &enc, 0, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_PRESPD);
    float distance = g_mode3.H3_PREMM;
    g_mode3.H3_PREMM = 0.0f;
    for (unsigned i = 0; i < 100; ++i) Map_Step(&photo, &enc, 0, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_SPEED);
    g_mode3.H3_PREMM = distance;
    enc.speed_l = enc.speed_r = 25;
    for (unsigned i = 0; i < 20 && !Mode3_IsOptical(); ++i) {
        Map_Step(&photo, &enc, 0, t += 10U);
    }
    assert(Map_GetMode() == MAP_SEGMENTED && Mode3_IsOptical() && Map_IsRunning());
    assert(m->segment == 0U);
    assert(Map_Get()->odo_mm > 0.0f);
    enc.speed_l = enc.speed_r = 0;
    Map_Step(&photo, &enc, 0, t += 10U);
    nearf(Map_Get()->speed, g_mode3.O3_UP);
    nearf(g_params.map_oscale, old_scale);
    nearf(Line_GetParams()->speed_base, old_optical_base);

    Map_RunStop();
    Map_SetPose(2676, 548, 179.0f);
    Map_Step(&photo, &enc, 0, t += 10U);
    assert(Map_RunStart() == 0 && Mode3_IsOptical());
    enc.speed_l = enc.speed_r = 25;
    for (unsigned i = 0; i < 25; ++i) Map_Step(&photo, &enc, 0, t += 10U);
    assert(Map_IsRunning() && !Mode3_IsOptical());
    assert(Map_Get()->wp >= MODE3_M27_M28_MID_WP);
    puts("PASS: both segmented handoffs, pose guard and original profile isolation");
}

static void test_segmented_reverse(void)
{
    Mode3_Defaults();
    PhotoState photo = {.mask = 4U, .active = 1U};
    EncoderState enc = {0};
    uint32_t t = 1000U;
    Map_Init();
    Map_SetMode(MAP_SEGMENTED);

    Map_SetPose(2580, 551, -1.0f);
    Map_Step(&photo, &enc, 0.0f, t += 10U);
    assert(Map_Get()->rev == 1U);
    assert(Map_RunStart() == 0U && !Mode3_IsOptical());
    g_mode3.H3_PRESPD = 0.7f;
    for (unsigned i = 0; i < 100; ++i) Map_Step(&photo, &enc, 0.0f, t += 10U);
    nearf(Map_Get()->speed, g_mode3.H3_PRESPD);
    enc.speed_l = enc.speed_r = 25;
    for (unsigned i = 0; i < 20 && !Mode3_IsOptical(); ++i) {
        Map_Step(&photo, &enc, 0.0f, t += 10U);
    }
    assert(Map_IsRunning() && Mode3_IsOptical() && Mode3_Get()->segment == 26U);

    Map_RunStop();
    Map_SetPose(338, 1682, 41.0f);
    enc.speed_l = enc.speed_r = 0;
    Map_Step(&photo, &enc, 0.0f, t += 10U);
    assert(Map_Get()->rev == 1U);
    assert(Map_RunStart() == 0U && Mode3_IsOptical() && Mode3_Get()->segment == 0U);
    enc.speed_l = enc.speed_r = 25;
    for (unsigned i = 0; i < 24; ++i) {
        Map_Step(&photo, &enc, 0.0f, t += 10U);
    }
    assert(Map_IsRunning() && !Mode3_IsOptical());
    assert(Map_Get()->wp >= 312U);

    g_mode3.O390_ANG = 90.0f;
    float x = 1308.0f, y = 1160.0f, hd = 87.0f;
    assert(Mode3_Start(105U, x, y, 1U));
    uint8_t leg = Mode3_Get()->segment;
    x = 1309.0f; y = 1196.0f;
    mode3_frame(0x07U, &x, &y, &hd, &t);
    mode3_frame(0U, &x, &y, &hd, &t);
    assert(Mode3_Get()->phase == MODE3_BACK);
    mode3_frame(0x03U, &x, &y, &hd, &t);
    assert(Mode3_Get()->phase == MODE3_TURN && Mode3_Get()->side == -1);
    hd = 179.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    assert(Mode3_Get()->phase == MODE3_TRIM && Mode3_Get()->steer > 0.0f);
    hd = 177.0f;
    mode3_frame(4U, &x, &y, &hd, &t);
    assert(Mode3_Get()->phase == MODE3_LINE && Mode3_Get()->segment == leg - 1U);
    puts("PASS: reverse segmented handoffs and reverse optical corner anchoring");
}

static void test_creep_speed_and_pivot(void)
{
    Param_Init();
    Balance_Init();
    Balance_Enable();
    Balance_SetLineMode(1U);
    Balance_SetLineCalibration(3.41f, 195.0f, 0.6f, 1.0f);
    Balance_SetLineSpeed(0.7f);
    for (unsigned i = 0U; i < 160U; ++i) Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->speed_out, 1.02f);
    Balance_SpeedStep(8.0f, 8.0f);
    nearf(Balance_GetPidStatus().speed.actual, 8.0f);
    nearf(Balance_Get()->speed_out, -4.4895f);
    Balance_SpeedStep(8.0f, 8.0f);
    nearf(Balance_Get()->speed_out, -4.599f);

    Balance_SpeedStep(-5.0f, -5.0f);
    assert(Balance_GetPidStatus().speed.actual > 0.0f);
    Balance_SpeedStep(-5.0f, -5.0f);
    nearf(Balance_GetPidStatus().speed.actual, -5.0f);
    assert(Balance_Get()->speed_out > 0.0f);
    Balance_ResetSpeedFeedback();
    Balance_SpeedStep(0.5f, 0.5f);
    nearf(Balance_GetPidStatus().speed.actual, 0.5f);

    Balance_SetLineSpeed(-0.7f);
    Balance_SpeedStep(-5.0f, -5.0f);
    nearf(Balance_GetPidStatus().speed.actual, -5.0f);

    Balance_ResetSpeedLoop();
    Balance_SetLineSpeed(0.0f);
    Balance_SetLineCalibration(3.41f, 195.0f, 1.2f, 1.0f);
    Balance_SetCreepBrake(0.75f, 0.025f);
    Balance_SpeedStep(5.0f, 5.0f);
    nearf(Balance_Get()->speed_out, -3.875f);
    for (unsigned i = 0U; i < 16U; ++i) Balance_SpeedStep(5.0f, 5.0f);
    nearf(Balance_Get()->speed_out, -4.95f);
    for (unsigned i = 0U; i < 30U; ++i) Balance_SpeedStep(0.0f, 0.0f);
    nearf(Balance_Get()->speed_out, 0.0f);
    Balance_SetCreepBrake(0.0f, 0.0f);
    Balance_SetLineCalibration(0.0f, 0.0f, -1.0f, 0.0f);
    Balance_Disable();

    Mode3_Defaults();
    assert(Mode3_Start(105U, 1280.0f, 1196.0f, 0U));
    float x = 1280.0f, y = 1196.0f, heading = -1.0f;
    uint32_t t = 1000U;
    const Mode3Status *status = Mode3_Get();
    mode3_frame(4U, &x, &y, &heading, &t);
    nearf(status->speed, g_mode3.O3_UP);
    g_mode3.O390_TMO = 100.0f;
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    assert(status->phase == MODE3_TURN && status->steer > 0.0f);
    nearf(status->speed, 0.0f);
    for (unsigned i = 0; i < 10; ++i) mode3_frame(0U, &x, &y, &heading, &t);
    assert(status->phase == MODE3_RECOVER && status->reason == 1 && status->steer == 0.0f);

    assert(Mode3_Start(105U, x, y, 0U));
    g_mode3.O390_BMS = 100.0f;
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    for (unsigned i = 0; i < 10; ++i) mode3_frame(0U, &x, &y, &heading, &t);
    assert(status->phase == MODE3_RECOVER && status->reason == MODE3_BACK_TIMEOUT);
    nearf(status->speed, 0.0f);

    Mode3_Defaults();
    nearf(g_mode3.O390_BMS, 30000.0f);
    assert(Mode3_Start(105U, x, y, 0U));
    mode3_frame(0x1CU, &x, &y, &heading, &t);
    mode3_frame(0U, &x, &y, &heading, &t);
    t += 29980U;
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(status->phase == MODE3_BACK);
    mode3_frame(0U, &x, &y, &heading, &t);
    assert(status->phase == MODE3_RECOVER && status->reason == MODE3_BACK_TIMEOUT);
    puts("PASS: creep ramp, both overspeed directions and turn or reverse timeout");
}

int main(void)
{
    /* 断言失败会直接 abort，行缓冲的话前面 PASS 的进度全丢，
     * 看不到到底死在哪一条。改成无缓冲。 */
    setvbuf(stdout, NULL, _IONBF, 0);
    test_compensation();
    test_drive_signs();
    test_photo_and_route();
    test_line_derivative();
    test_line_gap_timeout();
    test_line_sharp_corner_classification();
    test_line_contextual_elements();
    test_line_corner_pair_outer_loss();
    test_line_element_parameter_isolation();
    test_telemetry_format();
    test_line_slowdown_uses_elapsed_time();
    test_line_ordinary_loss_uses_120_recovery();
    test_line_120_recovery_stages();
    test_line_turn_reserves_balance_output();
    test_line_search_turn_limit();
    test_pid_feedback();
    test_pivot_command_control();
    test_map_track();
    test_map_nearest_search();
    test_map_closed_loop();
    test_map_curve_speed();
    test_map_lap_calibration();
    test_hybrid_control();
    test_map_zone_splits_mode();
    test_hybrid_lost_line();
    test_lost_line_search();
    test_cp_fix_caps();
    test_rebound_seed();
    test_false_lost_extrapolate();
    test_latch_and_corner_search();
    test_reversed_zone_lookup();
    test_hybrid_steer_cap();
    test_landmark_classification();
    test_map_landmark_fix();
    test_map_rearm_after_finish();
    test_segmented_corner_transitions();
    test_mode3_straight_offset_speed();
    test_mode3_center_heading();
    test_segmented_turns();
    test_segmented_handoff();
    test_segmented_reverse();
    test_creep_speed_and_pivot();
    puts("All host checks passed; physical vehicle behavior remains unverified.");
    return 0;
}
