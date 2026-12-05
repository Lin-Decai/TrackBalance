#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

/* TIM2/TIM3 编码器测速：读当前计数与上次差分，不清硬件计数器。
 * 方向约定：前进为正。两路硬件计数极性见 app_config.h。
 * 计数单位：编码器 7 ppr、TI12 四倍频 -> 电机轴一圈 28 计数；
 * 输出轴一圈 = 28 × 减速比（减速比待实测）。 */
typedef struct {
    int16_t speed_l;    /* 本周期速度（counts/周期，前进为正） */
    int16_t speed_r;
    int32_t count_l;    /* Net counts since the first sample, forward positive. */
    int32_t count_r;
} EncoderState;

void Encoder_Init(void);
void Encoder_Update(void);
const EncoderState *Encoder_Get(void);

#endif /* ENCODER_H */
