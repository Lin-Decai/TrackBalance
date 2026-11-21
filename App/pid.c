#include "pid.h"

void Pid_Init(Pid *pid)
{
    if (pid == 0) {
        return;
    }
    pid->Target = 0.0f;
    pid->Actual = 0.0f;
    pid->Actual1 = 0.0f;
    pid->Out = 0.0f;
    pid->OutRaw = 0.0f;
    pid->OutSoftZone = 0.0f;
    pid->Error0 = 0.0f;
    pid->Error1 = 0.0f;
    pid->ErrorInt = 0.0f;
    pid->primed = 0U;
}

void Pid_Reset(Pid *pid)
{
    if (pid == 0) {
        return;
    }
    pid->Out = 0.0f;
    pid->OutRaw = 0.0f;
    pid->Error0 = 0.0f;
    pid->Error1 = 0.0f;
    pid->ErrorInt = 0.0f;
    pid->primed = 0U;
}

void Pid_Update(Pid *pid)
{
    if (pid == 0) {
        return;
    }

    pid->Error1 = pid->Error0;
    pid->Error0 = pid->Target - pid->Actual;

    /* 微分作用在测量值的变化上（江协 06 的做法）：目标突变不会造成微分冲击。 */
    float d_term = 0.0f;
    if (pid->primed != 0U) {
        d_term = -pid->Kd * (pid->Actual - pid->Actual1);
    } else {
        pid->primed = 1U;
    }

    if (pid->Ki != 0.0f) {
        /* 条件积分：先用假想输出判断是否已经顶到限幅、且误差还在同方向推，
         * 此时不累加积分，避免积分卡死在最大值变成固定偏置。 */
        float tentative = pid->Kp * pid->Error0 + pid->Ki * pid->ErrorInt + d_term;
        uint8_t push_up = ((tentative >= pid->OutMax) && (pid->Error0 > 0.0f)) ? 1U : 0U;
        uint8_t push_dn = ((tentative <= pid->OutMin) && (pid->Error0 < 0.0f)) ? 1U : 0U;

        if (push_up == 0U && push_dn == 0U) {
            pid->ErrorInt += pid->Error0;
            if (pid->ErrorIntMax > pid->ErrorIntMin) {
                if (pid->ErrorInt > pid->ErrorIntMax) {
                    pid->ErrorInt = pid->ErrorIntMax;
                } else if (pid->ErrorInt < pid->ErrorIntMin) {
                    pid->ErrorInt = pid->ErrorIntMin;
                }
            }
        }
    } else {
        pid->ErrorInt = 0.0f;
    }

    float out = pid->Kp * pid->Error0
              + pid->Ki * pid->ErrorInt
              + d_term;

    pid->OutRaw = out;
    /* A_SOFT=0 保持原行为。开启后，补偿在零点附近连续变化，避免
     * +OutOffset/-OutOffset 直接跳变；它不是最小启动占空比保证。 */
    float offset = pid->OutOffset;
    float magnitude = (out < 0.0f) ? -out : out;
    if (pid->OutSoftZone > 0.0f && magnitude < pid->OutSoftZone) {
        offset *= magnitude / pid->OutSoftZone;
    }
    if (out > 0.0f) {
        out += offset;
    } else if (out < 0.0f) {
        out -= offset;
    }

    if (out > pid->OutMax) {
        out = pid->OutMax;
    } else if (out < pid->OutMin) {
        out = pid->OutMin;
    }

    pid->Out = out;
    pid->Actual1 = pid->Actual;
}
