#include "app_main.h"
#include "main.h"
#include "app_config.h"
#include "attitude.h"
#include "balance.h"
#include "comm.h"
#include "encoder.h"
#include "imu_bmi320.h"
#include "led.h"
#include "line_track.h"
#include "map_track.h"
#include "segmented_track.h"
#include "motor.h"
#include "param.h"
#include "photoelectric.h"
#include "settings.h"
#include <math.h>

/* newlib assertion failures must stop the motors before the fatal halt.
 * Avoid pulling stderr formatting into the firmware just for that path. */
__attribute__((noreturn))
void __wrap___assert_func(const char *file, int line, const char *func, const char *expr)
{
    (void)file;
    (void)line;
    (void)func;
    (void)expr;
    Motor_Stop();
    Error_Handler();
    for (;;) {}
}

static uint32_t s_last_control;
static uint32_t s_imu_ok_tick;
static float s_dt_s;
#if APP_AUTO_START
static uint8_t s_auto_started;
#endif
#if APP_STALL_PROTECT
static uint32_t s_stall_ms;
static uint32_t s_enc_ms;   /* 单侧轮速长时间为 0 的累计时间（编码器失效/单侧堵转） */
static uint32_t s_nomove_ms; /* 要它走却不走的累计时间（占空比不够高时也能抓到） */
#endif

/* 速度环窗口累积：角度环每个周期都累加，攒够 SPEED_LOOP_DIVIDER 个再平均一次，
 * 等价于江协参考程序「每 50ms 读一次编码器再清零」，量化噪声小一个数量级。 */
static uint32_t s_speed_div;
static float    s_speed_acc_l;
static float    s_speed_acc_r;

void App_Init(void)
{
    Param_Init();

    Motor_Init();      /* 内部先把四路 PWM 清 0，上电不驱动电机 */
    Encoder_Init();
    Photo_Init();
    Line_Init();
    Map_Init();
    Mode3_Defaults();

    /* IMU 未焊/损坏时不让整机卡死：失败后由 Imu_Task 每秒重试。 */
    (void)Imu_Init();
    Attitude_Init();
    Balance_Init();

    /* 参数 Flash 保存：有有效记录就覆盖上面加载的默认值。 */
    Settings_Init();

    s_last_control = HAL_GetTick();
    s_imu_ok_tick = s_last_control;
    s_speed_div = 0U;
    s_speed_acc_l = 0.0f;
    s_speed_acc_r = 0.0f;

    Led_Init();

    Comm_Init();
}

void App_Poll(void)
{
    uint32_t now = HAL_GetTick();

    Photo_Update(now);
    Comm_Poll();

    /* 从「平衡中」退出时把参数落盘（电机已停，擦写不影响控制）。 */
    Settings_Poll();

    /* 板载 LED 状态指示（PC13 / LED1）：
     *   待机(含手动 DISABLE) 呼吸灯
     *   平衡中(ENABLE 未跑循迹) 慢闪 1Hz
     *   循迹中 常亮
     *   STOP 斜坡中 快闪 5Hz
     *   保护性停机(倒地/IMU/堵转) 三短一长
     */
    {
        uint8_t why = Balance_GetDisableReason();
        if (Balance_IsEnabled() == 0U) {
            Led_SetState((why == BAL_WHY_NONE || why == BAL_WHY_USER)
                         ? LED_ST_IDLE : LED_ST_FAULT);
        } else if (Line_IsRunning() != 0U) {
            Led_SetState((Line_GetRunState() == TRACK_RUN_STOPPING)
                         ? LED_ST_STOPPING : LED_ST_LINE);
        } else {
            Led_SetState(LED_ST_BALANCE);
        }
        Led_Poll();
    }

    /* 角度环节拍：control_period_ms（默认 10ms = 100Hz）。 */
    uint32_t elapsed = now - s_last_control;
    if (elapsed >= g_params.control_period_ms) {
        s_last_control = now;
        s_dt_s = (float)elapsed / 1000.0f;

        Imu_Task(now);
        Encoder_Update();
        (void)Imu_Update();
        Attitude_Update(Imu_Get(), s_dt_s);

        const Attitude *att = Attitude_Get();
        const EncoderState *enc = Encoder_Get();
        const PhotoState *ph = Photo_Get();

        if (att->valid != 0U) {
            s_imu_ok_tick = now;
        }

#if APP_AUTO_START
        /* 上电自动进入平衡：IMU 有有效数据且延时到点后自行使能。 */
        if (s_auto_started == 0U && att->valid != 0U &&
            now >= APP_AUTO_START_DELAY_MS) {
            Balance_Enable();
            s_auto_started = 1U;
        }
#endif

        /* 陀螺 Z 轴角速度（°/s）。IMU 失效时送 0，避免继续积分旧角速度。 */
        /* 偏航角速度扣掉零偏：地图循迹靠它积分航向，不扣会每秒凭空转 1~3°。 */
        float yaw_dps = (att->valid != 0U)
                      ? (Imu_GyrToDps(Imu_Get()->gz) - g_params.yaw_bias_dps)
                      : 0.0f;
        Line_SetYawRate(yaw_dps);
        Balance_SetYawRate(yaw_dps);   /* 转向环可选用陀螺反馈（T_GYR） */

        /* 纯感知循迹：五路光电 -> 状态机 -> 差速/速度目标。
         * 即使不在使用，也要跑一拍，保证 LINE ON 后切回来时状态是新的。 */
        Line_SetChassis(enc->speed_l, enc->speed_r);
        Line_Step(ph, now);

        /* 模式仲裁：谁在开车只有这一处决定。
         *   地图模式（OPEN/HYBRID）优先，输出同样单位的目标速差/速度；
         *   否则走纯感知；两者都不用时退出循迹模式。 */
        /* 位姿推算永远在跑：里程标定（MILE 命令）和模式切换都需要连续的里程。 */
        Mode3_SetPitchRate(att->valid ? att->pitch_rate_dps : INFINITY);
        Map_Step(ph, enc, yaw_dps, now);

        /* PH 诊断已按 Flash 预算删除（换成 SPEEDTEST/TURNTEST 命令，见 md 第 10 节）*/


        float creep_i = -1.0f;
        float line_cpm = 0.0f;
        float track_mm = 0.0f;
        float turn_limit = 0.0f;
        BalanceLineTurnMode turn_mode = BAL_LINE_TURN_DEFAULT;
        uint8_t map_running = Map_GetMode() != MAP_OFF && Map_IsRunning();
        uint8_t line_running = Map_GetMode() == MAP_OFF && Line_IsEnabled();
        float pivot = Balance_PivotTestStep(yaw_dps * s_dt_s, att->valid && !map_running && !line_running);
        if (pivot != 0.0f) {
            Balance_SetLineMode(1U);
            Balance_SetLineSpeed(0.0f);
            Balance_SetLineSteer(pivot);
            turn_limit = fabsf(pivot);
            turn_mode = BAL_LINE_TURN_PIVOT;
            creep_i = g_mode3.O3_I;
        } else if (map_running) {
            const MapStatus *ms = Map_Get();
            if (Map_GetMode() == MAP_SEGMENTED) {
                const Mode3Status *optical = Mode3_Get();
                line_cpm = Mode3_IsOptical() ? g_mode3.P3_CPM : g_mode3.H3_CPM;
                track_mm = g_mode3.H3_TRACK;
                if (Mode3_TakeSpeedReset()) {
                    Balance_ResetSpeedLoop();
                    Balance_ResetSpeedFeedback();
                    s_speed_div = 0U;
                    s_speed_acc_l = s_speed_acc_r = 0.0f;
                }
                if (Mode3_IsOptical()) {
                    creep_i = g_mode3.O3_I;
                    turn_limit = optical->pwm;
                    turn_mode = (optical->phase == MODE3_TURN || optical->phase == MODE3_TRIM ||
                                 optical->phase == MODE3_SEARCH)
                                ? BAL_LINE_TURN_PIVOT : BAL_LINE_TURN_REENTRY;
                } else {
                    turn_limit = Map_CenterTurnPwm();
                    if (turn_limit > 0.0f) turn_mode = BAL_LINE_TURN_HEADING;
                }
                Balance_SetMode3Motion(ms->speed, ms->steer);
            } else {
                Balance_SetLineSteer(ms->steer);
                Balance_SetLineSpeed(ms->speed);
            }
            Balance_SetLineMode(1U);
        } else if (line_running) {
            const LineStatus *line = Line_Get();
            if (line->run_state != TRACK_RUN_STOPPING) {
                turn_limit = line->turn_duty;
                if (line->element == LINE_E_SEARCH) {
                    turn_mode = BAL_LINE_TURN_SEARCH;
                } else if (turn_limit > 0.0f) {
                    turn_mode = BAL_LINE_TURN_REENTRY;
                }
            }
            if (line->reset_speed != 0U) {
                Balance_ResetSpeedLoop();
            }
            Balance_SetLineMode(1U);
            Balance_SetLineSteer(line->steer);
            Balance_SetLineSpeed(line->speed);
        } else {
            Balance_SetLineMode(0U);
        }

        Balance_SetLineCalibration(line_cpm, track_mm, creep_i, g_mode3.O3_OVR);
        Balance_SetLineTurnLimit(turn_mode, turn_limit);

        /* 角度环先跑：江协的 TIM1 ISR 里也是 Count0（角度）块在前、
         * Count1（速度）块在后，同一拍里角度用上一拍的目标倾角。 */
        Balance_AngleStep(att->pitch_deg);

        /* 速度环：攒够窗口才更新一次（默认 5 x 10ms = 50ms = 20Hz）。 */
        s_speed_acc_l += (float)enc->speed_l;
        s_speed_acc_r += (float)enc->speed_r;
        ++s_speed_div;
        if (s_speed_div >= SPEED_LOOP_DIVIDER) {
            s_speed_div = 0U;
            Balance_SpeedStep(s_speed_acc_l / (float)SPEED_LOOP_DIVIDER,
                              s_speed_acc_r / (float)SPEED_LOOP_DIVIDER);
            s_speed_acc_l = 0.0f;
            s_speed_acc_r = 0.0f;
        }

        if (Balance_IsEnabled() != 0U) {
            const BalanceOutput *out = Balance_Get();

#if APP_STALL_PROTECT
            /* 堵转判定：任一侧输出够大但对应车轮不转 = 卡住/顶死。
             * 本板没有电流采样，这是唯一能软件实现的过载保护。
             * 判「任一侧」而不是「两侧都不转」：车斜顶在墙角时往往只有
             * 一侧被顶死，另一侧还在打滑，用旧逻辑永远不报堵转。 */
            int32_t duty_l = (out->left < 0) ? -(int32_t)out->left : (int32_t)out->left;
            int32_t duty_r = (out->right < 0) ? -(int32_t)out->right : (int32_t)out->right;
            int32_t spd_l = (enc->speed_l < 0) ? -(int32_t)enc->speed_l : (int32_t)enc->speed_l;
            int32_t spd_r = (enc->speed_r < 0) ? -(int32_t)enc->speed_r : (int32_t)enc->speed_r;

            if ((duty_l >= MOTOR_STALL_DUTY && spd_l <= MOTOR_STALL_SPEED) ||
                (duty_r >= MOTOR_STALL_DUTY && spd_r <= MOTOR_STALL_SPEED)) {
                s_stall_ms += elapsed;
            } else {
                s_stall_ms = 0U;
            }

            /* 单侧完全不转的检测：一侧有明确转速、另一侧长时间为 0，
             * 且两侧都在出力（说明不是正常转弯）。
             * 2026-11-22 实测：右编码器间歇失效时 SR 恒为 0，转向环据此
             * 一路加大右轮输出，车最终原地转了 180 度；而堵转保护门槛是
             * 85% 占空比，58% 时永远不触发。
             * 编码器坏了和轮子堵死对上层是同一现象，统一按堵转处理。 */
            /* 只有"这一侧被要求出力（占空比高于启动门槛）却完全不转"才算故障。
             * 绕环时内轮占空比只有 30% 出头、本来就不转，旧判据（任一侧 >=40）
             * 会把它误判成堵转并停机 —— 2026-11-22 21:xx 实车就是死在出环那一刻。 */
            if (((spd_l >= 5 && spd_r <= 1 && duty_r >= 55) ||
                 (spd_r >= 5 && spd_l <= 1 && duty_l >= 55))) {
                s_enc_ms += elapsed;
            } else {
                s_enc_ms = 0U;
            }

            /* 「要它走却走不动」：目标速度明显 > 0，两轮却都接近 0。
             * 覆盖上面两条判据都漏掉的情况 —— 2026-11-24 20:09 实车顶死在
             * M13→M14 直道上：占空比只有 -53%/-45%（俯仰误差小，角度环给不了
             * 更大），SL=SR=0 持续 15 秒都没触发任何保护，车就那么趴着耗电。
             * 这里不看占空比，只问"命令它走、它走了没有"。 */
            {
                BalancePidStatus ps = Balance_GetPidStatus();
                float want = ps.speed.target;
                if (want < 0.0f) {
                    want = -want;
                }
                if ((want >= 3.0f) && (spd_l <= 1) && (spd_r <= 1)) {
                    s_nomove_ms += elapsed;
                } else {
                    s_nomove_ms = 0U;
                }
            }
#endif

            /* IMU 掉线、倾角超限、堵转：立即退出平衡并停机。 */
            if ((uint32_t)(now - s_imu_ok_tick) > APP_IMU_STALL_MS) {
                Balance_DisableWithReason(BAL_WHY_IMU);
                Line_Disable();   /* 任何保护性停机都退出循迹，必须手动重新 LINE ON */
                Map_RunStop();    /* 地图同理：否则 RUN 还报在跑、速度却是 0 */
                Motor_Stop();
            }
#if APP_FALL_PROTECT
            else if (att->pitch_deg > g_params.fall_angle_deg ||
                     att->pitch_deg < -g_params.fall_angle_deg) {
                Balance_DisableWithReason(BAL_WHY_FALL);
                Line_Disable();
                Map_RunStop();
                Motor_Stop();
            }
#endif
#if APP_STALL_PROTECT
            else if (s_stall_ms >= MOTOR_STALL_MS) {
                Balance_DisableWithReason(BAL_WHY_STALL);
                Line_Disable();
                Map_RunStop();
                Motor_Stop();
                s_stall_ms = 0U;
                s_enc_ms = 0U;
                s_nomove_ms = 0U;
            }
            else if (s_nomove_ms >= MOTOR_NOMOVE_MS) {
                /* 目标速度和实际速度长期对不上：车被挡住 / 轮子被卡。
                 * 停机比继续趴着耗电安全，而且 WHY=STALL 会亮故障灯、
                 * 上位机也能一眼看出来，不用再靠人盯日志。 */
                Balance_DisableWithReason(BAL_WHY_STALL);
                Line_Disable();
                Map_RunStop();
                Motor_Stop();
                s_nomove_ms = 0U;
                s_stall_ms = 0U;
                s_enc_ms = 0U;
            }
            else if (s_enc_ms >= MOTOR_ONE_SIDE_MS) {
                /* 一侧在转、另一侧持续为 0：编码器失效或单侧堵转。
                 * 不停车的话转向环会把这当成"车在偏"，越纠越偏直到原地打转。 */
                Balance_DisableWithReason(BAL_WHY_STALL);
                Line_Disable();
                Map_RunStop();
                Motor_Stop();
                s_enc_ms = 0U;
                s_stall_ms = 0U;
                s_nomove_ms = 0U;
            }
#endif
            else {
                Motor_Set(out->left, out->right);
            }
        } else {
#if APP_STALL_PROTECT
            /* 退出平衡时两个计时器都要清：留着旧值会让下次 ENABLE 后
             * 提前触发保护（看起来像"一开平衡就停机"）。 */
            s_stall_ms = 0U;
            s_enc_ms = 0U;
            s_nomove_ms = 0U;
#endif
        }
    }
}
