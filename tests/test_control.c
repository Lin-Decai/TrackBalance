/* Actual production modules + synthetic sensor values. No hardware connection. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "main.h"
#include "pid.h"
#include "param.h"
#include "balance.h"
#include "photoelectric.h"
#include "line_track.h"
#include "map_track.h"

HostGpio g_host_gpio_b;
static uint32_t now_ms;
uint32_t HAL_GetTick(void) { return now_ms; }

static void nearf(float actual, float expected)
{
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
    Balance_StartTurnTest(20.0f, 1000U);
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

static void test_line_search_timeout_stops_steer(void)
{
    PhotoState photo = {0};
    uint32_t t = now_ms;

    Line_Init();
    LineParams *params = Line_GetParams();
    params->lost_ms = 10U;
    params->search_timeout_ms = 100U;
    params->start_ramp_ms = 0U;
    params->steer_ramp = 4.0f;
    Line_Start(t);

    photo.mask = 0x10U;
    photo.active = 1U;
    photo.pos = 100;
    Line_Step(&photo, t += 10U);

    photo.mask = 0U;
    photo.active = 0U;
    photo.lost = 1U;
    Line_Step(&photo, t += 10U);
    assert(Line_Get()->state == TRACK_ST_LOST);
    for (uint32_t i = 0U; i < 10U; ++i) {
        Line_Step(&photo, t += 10U);
    }
    assert(Line_Get()->speed == 0.0f);
    assert(Line_Get()->steer == 0.0f);
    now_ms = t;
    puts("PASS: search timeout removes the residual steering command");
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

        Map_Init();
        Map_ClearPath();
        Map_SetTrack(1U);
        Map_SetPose(302, 1324, 270.0f);   /* 小图左边缘，朝 -Y；该处左法向是 +X */
        Map_SetMode(MAP_HYBRID);
        Map_RunStart();
        for (uint32_t k = 0U; k < 20U; ++k) {
            Map_Step(&phy, &enc, 0.0f, 2000U + (k * 10U));
        }
        m = Map_Get();
        assert(m->x_mm > 320.0f);          /* 位姿应往左（+X）挪 */

        Map_Init();
        Map_ClearPath();
        Map_SetTrack(1U);
        Map_SetPose(302, 1324, 270.0f);
        Map_SetMode(MAP_OPEN);
        Map_RunStart();
        for (uint32_t k = 0U; k < 20U; ++k) {
            Map_Step(&phy, &enc, 0.0f, 3000U + (k * 10U));
        }
        m = Map_Get();
        nearf(m->x_mm, 302.0f);            /* 纯开环不能被光电拖动 */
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

int main(void)
{
    test_compensation();
    test_drive_signs();
    test_photo_and_route();
    test_line_derivative();
    test_line_gap_timeout();
    test_line_sharp_corner_classification();
    test_line_slowdown_uses_elapsed_time();
    test_line_search_timeout_stops_steer();
    test_pid_feedback();
    test_map_track();
    test_map_nearest_search();
    test_map_closed_loop();
    test_map_curve_speed();
    puts("All host checks passed; physical vehicle behavior remains unverified.");
    return 0;
}
