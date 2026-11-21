#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

/* TIM2/TIM3 编码器测速：读当前计数与上次差分，不清硬件计数器。
 * 方向约定：前进为正。2026-11-16 实测：前进时左计数增加、右计数减少（右编码器镜像），
 * 故 speed_l = +dl、speed_r = -dr，两路同号相加。
 * 计数单位：编码器 7 ppr、TI12 四倍频 -> 电机轴一圈 28 计数；
 * 输出轴一圈 = 28 × 减速比（减速比待实测）。 */
typedef struct {
    int32_t count_l;    /* 累计计数 */
    int32_t count_r;
    int16_t speed_l;    /* 本周期速度（counts/周期，前进为正） */
    int16_t speed_r;
} EncoderState;

void Encoder_Init(void);
void Encoder_Update(void);
const EncoderState *Encoder_Get(void);

#endif /* ENCODER_H */
