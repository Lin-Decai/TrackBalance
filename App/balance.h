#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>

/* 平衡控制，结构与江协科技平衡车「06-平衡车程序优化」对齐：
 *
 *   100Hz 角度环：AnglePID(Target = 目标倾角) → AvePWM
 *                  Left = AvePWM - DifPWM/2，Right = AvePWM + DifPWM/2
 *                  （负占空比前进，因此正 DifPWM 对应右转）
 *   20Hz  速度环：SpeedPID → AnglePID.Target
 *                  TurnPID（差速闭环）→ DifPWM
 *
 * 与参考实现的差异只来自硬件，代码里逐条注明。 */
typedef struct {
    float angle_out;   /* 角度环输出（PWM 基础量 AvePWM） */
    float angle_raw;   /* 静摩擦补偿/限幅之前的角度 PID 输出 */
    float speed_out;   /* 速度环输出 = 目标倾角 */
    float turn_out;    /* 转向差速闭环输出 = DifPWM */
    int16_t left;      /* 左轮占空比 */
    int16_t right;     /* 右轮占空比 */
} BalanceOutput;

/* PID 可视化用：每个控制环「本拍实际使用的」目标值和实际值成对返回。
 * 由 comm.c 的 PID 命令打包成一行发给 PC 端 tools/BalanceCarControl。 */
typedef struct {
    float target;
    float actual;
} BalancePidReading;

typedef struct {
    BalancePidReading angle;
    BalancePidReading speed;
    BalancePidReading turn;
    uint32_t angle_ms;   /* 角度环最后一次更新的时刻 */
    uint32_t speed_ms;   /* 速度环和转向环最后一次更新的时刻 */
    uint8_t valid;       /* bit0 角度、bit1 速度、bit2 转向 */
} BalancePidStatus;

/* 最近一次退出平衡的原因，用于现场诊断。 */
#define BAL_WHY_NONE    0U   /* 还在平衡 / 从未关闭 */
#define BAL_WHY_USER    1U   /* DISABLE 命令 */
#define BAL_WHY_FALL    2U   /* 倾角超过 fall_angle_deg */
#define BAL_WHY_IMU     3U   /* IMU 连续无数据 */
#define BAL_WHY_STALL   4U   /* 电机堵转：输出很大但编码器不动 */

void Balance_Init(void);
void Balance_Enable(void);
void Balance_Disable(void);
void Balance_DisableWithReason(uint8_t why);
uint8_t Balance_IsEnabled(void);
uint8_t Balance_GetDisableReason(void);

/* 短时测试：按指定速度/转向持续 ms，到点自动回到正常目标（0）。 */
void Balance_StartSpeedTest(float speed, uint32_t ms);
void Balance_StartTurnTest(float bias, uint32_t ms);

/* ---- 循迹模式接口（由 line_track 驱动） ----
 * 循迹转向不经过 20Hz 的 TurnPID，而是把差速量直接叠加到 100Hz 角度环，
 * 否则转向指令的更新率(20Hz)跟不上偏差变化，直道会画龙。
 *
 * line_speed 覆盖 g_params.target_speed；单位 counts/10ms。
 * line_steer 为差速 PWM（右正），与 TurnPID 输出叠加后限幅。 */
void Balance_SetLineMode(uint8_t on);
void Balance_SetLineSteer(float dif_pwm);
void Balance_SetLineSpeed(float speed);

/* 角度环（对应江协 Count0>=10 那一段，100Hz）：
 * 读 AnglePID → 算 AvePWM → 叠加 DifPWM → 限幅 → 更新 left/right。
 * pitch_deg 前倾为正（本工程标定：前倾 → 负占空比 = 前进）。 */
void Balance_AngleStep(float pitch_deg);

/* 速度环（对应江协 Count1>=50 那一段，20Hz）：
 * SpeedPID → AnglePID.Target；TurnPID（差速）→ DifPWM。
 * speed_l/r 为本窗口内的平均速度（前进为正，单位 counts/角度环周期）。 */
void Balance_SpeedStep(float speed_l, float speed_r);

const BalanceOutput *Balance_Get(void);
BalancePidStatus Balance_GetPidStatus(void);

#endif /* BALANCE_H */
