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
    /* Left wheel too fast: correction makes its forward duty smaller. */
    assert(Balance_Get()->left > Balance_Get()->right);
    Balance_Disable();
    Balance_AngleStep(10.0f);
    assert(Balance_Get()->left == 0 && Balance_Get()->right == 0);

    Balance_Enable();
    g_params.speed_kp = 1.0f;
    g_params.target_speed = 10.0f;
    Balance_StartTurnTest(20.0f, 1000U);
    Balance_SpeedStep(0.0f, 0.0f);
    assert(Balance_Get()->speed_out > 0.0f && Balance_Get()->turn_out > 0.0f);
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

int main(void)
{
    test_compensation();
    test_drive_signs();
    test_photo_and_route();
    test_line_derivative();
    test_pid_feedback();
    puts("All host checks passed; physical vehicle behavior remains unverified.");
    return 0;
}
