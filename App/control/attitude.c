#include "attitude.h"
#include "param.h"
#include <math.h>

#define RAD_TO_DEG   (180.0f / 3.14159265f)
/* 陀螺权重；加速度计做低频修正。
 * 2026-11-17 由 0.98 改为 0.99，与江协参考程序的 Alpha=0.01（加速度占 1%）一致。
 * 前提是陀螺零偏已经用 CALGYRO 标定过，否则收敛会更慢。 */
#define COMP_ALPHA   0.99f

static Attitude s_att;

/* 陀螺零偏自校准状态 */
static float    s_cal_sum;
static float    s_cal_sum_z;   /* 偏航轴同一次静止采样累加 */
static uint32_t s_cal_n;
static uint8_t  s_cal_active;

void Attitude_StartGyroCal(void)
{
    s_cal_sum = 0.0f;
    s_cal_sum_z = 0.0f;
    s_cal_n = 0U;
    s_cal_active = 1U;
}

static float wrap180(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg < -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

void Attitude_Init(void)
{
    s_att.pitch_rate_dps = 0.0f;
    s_att.pitch_deg = 0.0f;
    s_att.acc_x_deg = 0.0f;
    s_att.acc_y_deg = 0.0f;
    s_att.valid = 0U;
}

void Attitude_Update(const ImuRaw *imu, float dt_s)
{
    if (imu == 0 || imu->ready == 0U || dt_s <= 0.0f) {
        /* 数据无效时明确置位，避免上层拿冻结角度继续闭环。 */
        s_att.valid = 0U;
        return;
    }

    float ax = Imu_AccToG(imu->ax);
    float ay = Imu_AccToG(imu->ay);
    float az = Imu_AccToG(imu->az);

    s_att.acc_x_deg = atan2f(ax, az) * RAD_TO_DEG;
    s_att.acc_y_deg = atan2f(ay, az) * RAD_TO_DEG;

    float acc_deg;
    float gyro_raw;
    if (g_params.pitch_axis != 0U) {
        acc_deg = s_att.acc_y_deg;
        gyro_raw = Imu_GyrToDps(imu->gx);   /* Y 为前后轴 → 绕 X 轴转 */
    } else {
        acc_deg = s_att.acc_x_deg;
        gyro_raw = Imu_GyrToDps(imu->gy);   /* X 为前后轴 → 绕 Y 轴转 */
    }

    /* 陀螺零偏自校准：静止时取平均，之后从角速度里扣掉。
     * 不做这一步，零偏会被互补滤波积分成固定角度误差
     * （α=0.98、100Hz 下，6°/s 的零偏约等于 3° 的角度偏差）。 */
    if (s_cal_active != 0U) {
        /* 俯仰轴和偏航轴用同一次静止采样一起标：
         * 俯仰轴给平衡环用，偏航轴给地图循迹积分航向用 —— 后者不标 15 秒能漂 30°。 */
        s_cal_sum += gyro_raw;
        s_cal_sum_z += Imu_GyrToDps(imu->gz);
        if (++s_cal_n >= ATT_GYRO_CAL_SAMPLES) {
            g_params.gyro_bias_dps = s_cal_sum / (float)s_cal_n;
            g_params.yaw_bias_dps = s_cal_sum_z / (float)s_cal_n;
            s_cal_active = 0U;
        }
    }

    float rate_dps = gyro_raw - g_params.gyro_bias_dps;

    /* 先减零点再展开：直立时原始角可能在 ±180°，直接 atan2 会在
     * +179.9/-179.9 之间跳变，平衡环会被这个跳变打死。 */
    float s = (g_params.pitch_sign < 0.0f) ? -1.0f : 1.0f;
    float target = wrap180(s * (acc_deg - g_params.pitch_zero_deg));
    /* 右手系下 d(atan2(ax,az))/dt = -ω_y；角度方向翻转时角速度必须同号翻转，
     * 否则陀螺项和加速度计项互相打架。 */
    float rate = -s * rate_dps;
    s_att.pitch_rate_dps = rate;

    s_att.pitch_deg = wrap180(COMP_ALPHA * (s_att.pitch_deg + rate * dt_s)
                            + (1.0f - COMP_ALPHA) * target);
    s_att.valid = 1U;
}

const Attitude *Attitude_Get(void)
{
    return &s_att;
}

void Attitude_SetZeroFromNow(void)
{
    g_params.pitch_zero_deg = (g_params.pitch_axis != 0U) ? s_att.acc_y_deg
                                                          : s_att.acc_x_deg;
    s_att.pitch_deg = 0.0f;
}
