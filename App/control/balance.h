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
    float speed_out;   /* 速度环输出 = 目标倾角 */
    float turn_out;    /* 转向差速闭环输出 = DifPWM */
    int16_t left;      /* 左轮占空比 */
    int16_t right;     /* 右轮占空比 */
} BalanceOutput;

/* PID 可视化用：每个控制环「本拍实际使用的」目标值和实际值成对返回。
 * 由 comm.c 的 PID 命令打包成一行发给上位机（tools/BluetoothConsole 的曲线页）。 */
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
/* Zero pivot_pwm selects the timed wheel-speed difference test. */
void Balance_StartTurnTest(float target, uint32_t ms, float pivot_pwm);
void Balance_CancelPivotTest(void);
float Balance_PivotTestStep(float yaw_delta, uint8_t permitted);

/* ---- 循迹模式接口（由 line_track 驱动） ----
 * 循迹层输出目标速度和目标速差。目标速差作为 TurnPID 的输入，由 20Hz 的
 * 转向环闭环成 DifPWM；不直接叠加占空比，避免单轮掉到静摩擦门槛以下。
 *
 * line_speed 覆盖 g_params.target_speed；单位 counts/10ms。
 * line_steer 为目标速差（counts/10ms，右转为正），由 TurnPID 执行。 */
void Balance_SetLineMode(uint8_t on);
void Balance_SetLineSteer(float speed_diff);
void Balance_SetMode3Motion(float speed, float steer);
void Balance_SetLineSpeed(float speed);
void Balance_ResetSpeedLoop(void);
void Balance_ResetSpeedFeedback(void);

typedef enum {
    BAL_LINE_TURN_DEFAULT,
    BAL_LINE_TURN_SEARCH,
    BAL_LINE_TURN_REENTRY,
    BAL_LINE_TURN_PIVOT,
    BAL_LINE_TURN_HEADING
} BalanceLineTurnMode;

void Balance_SetLineCalibration(float cpm, float track_mm, float creep_i, float creep_over);
void Balance_SetCreepBrake(float kp, float ki);
void Balance_SetLineTurnLimit(BalanceLineTurnMode mode, float duty);
/* 把陀螺测到的偏航角速度送进来（°/s，逆时针为正）。
 * 转向环可以用它替代/融合编码器差速作为反馈，见 T_GYR 参数。 */
void Balance_SetYawRate(float dps);

/* 角度环（对应江协 Count0>=10 那一段，100Hz）：
 * 读 AnglePID → 算 AvePWM → 叠加 DifPWM → 限幅 → 更新 left/right。
 * pitch_deg 前倾为正（本工程标定：前倾 → 负占空比 = 前进）。 */
void Balance_AngleStep(float pitch_deg);

/* 速度环（对应江协 Count1>=50 那一段，20Hz）：
 * SpeedPID → AnglePID.Target；TurnPID（差速）→ DifPWM。
 * speed_l/r 为本窗口内的平均速度（前进为正，单位 counts/10ms）。 */
void Balance_SpeedStep(float speed_l, float speed_r);

const BalanceOutput *Balance_Get(void);
BalancePidStatus Balance_GetPidStatus(void);

#endif /* BALANCE_H */
