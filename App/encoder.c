#include "encoder.h"
#include "tim.h"

static EncoderState s_state;
static uint16_t s_last_l;
static uint16_t s_last_r;
static uint8_t s_started;

static int16_t wrap_delta(uint16_t now, uint16_t last)
{
    /* 16 位回绕差分；一个控制周期内不超过半圈。 */
    uint16_t d = (uint16_t)(now - last);
    return (d < 32768U) ? (int16_t)d : (int16_t)(d - 65536U);
}

void Encoder_Init(void)
{
    s_state.count_l = 0;
    s_state.count_r = 0;
    s_state.speed_l = 0;
    s_state.speed_r = 0;
    s_last_l = 0U;
    s_last_r = 0U;
    s_started = 0U;

    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK) {
        Error_Handler();
    }
}

void Encoder_Update(void)
{
    uint16_t now_l = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    uint16_t now_r = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

    if (s_started == 0U) {
        /* 第一次更新只建立基准，不产生虚假增量。 */
        s_last_l = now_l;
        s_last_r = now_r;
        s_started = 1U;
        return;
    }

    int16_t dl = wrap_delta(now_l, s_last_l);
    int16_t dr = wrap_delta(now_r, s_last_r);
    s_last_l = now_l;
    s_last_r = now_r;

    s_state.count_l += dl;
    s_state.count_r += dr;

    /* 前进为正。2026-11-16 测：前进时左计数增加、右计数减少（右编码器镜像），
     * 所以左取 +dl、右取 -dr，两路才能同号相加，avg_speed 不会互相抵消。 */
    s_state.speed_l = (int16_t)(dl);
    s_state.speed_r = (int16_t)(-dr);
}

const EncoderState *Encoder_Get(void)
{
    return &s_state;
}
