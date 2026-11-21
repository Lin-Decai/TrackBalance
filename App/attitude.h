#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>
#include "imu_bmi320.h"

/* 互补滤波俯仰角。
 * 安装轴向由 param 里的三个参数决定（蓝牙可改）：
 *   pitch_axis      0 = 取 ax，1 = 取 ay
 *   pitch_zero_deg  直立静止时的原始加速度角
 *   pitch_sign      +1/-1：同时翻转角度和角速度，保持二者自洽
 * acc_x_deg / acc_y_deg 是两轴加速度角（未减零点），用来确认安装方向。 */
typedef struct {
    float pitch_deg;      /* 前后倾角（已减零点，平衡环使用） */
    float pitch_rate_dps; /* 同轴、同符号且已扣零偏的角速度，仅供诊断 */
    float acc_x_deg;      /* atan2(ax, az) */
    float acc_y_deg;      /* atan2(ay, az) */
    uint8_t valid;        /* 最近一次 IMU 数据是否可用 */
    uint32_t updates;     /* 有效更新次数 */
} Attitude;

void Attitude_Init(void);
void Attitude_Update(const ImuRaw *imu, float dt_s);
const Attitude *Attitude_Get(void);

/* 把当前姿态记为 0°（扶正车静止后发 ZERO 命令）。 */
void Attitude_SetZeroFromNow(void);

/* 俯仰轴陀螺零偏自校准：开始后累计 ATT_GYRO_CAL_SAMPLES 次静止采样，
 * 取平均写入 g_params.gyro_bias_dps，之后互补滤波会自动扣掉。
 * 对应江协参考程序里的 `GY -= 16;`。 */
#define ATT_GYRO_CAL_SAMPLES  100U   /* 10ms × 100 = 1 秒 */
void Attitude_StartGyroCal(void);
uint8_t Attitude_GyroCalBusy(void);

#endif /* ATTITUDE_H */
