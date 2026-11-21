#include "motor.h"
#include "app_config.h"
#include "main.h"

/* 通道映射（与老师板一致）：
 * PA8=TIM1_CH1=L_IN2  PA9=CH2=L_IN1
 * PA10=TIM1_CH3=R_IN2 PA11=CH4=R_IN1
 * DRV8833: IN1=PWM & IN2=0 一侧；IN1=0 & IN2=PWM 另一侧；00=滑行。
 * 方向符号以实车标定为准（历史标定：负占空比=前进）。 */

static TIM_HandleTypeDef s_htim1;

static uint32_t duty_to_ccr(int32_t pct)
{
    uint32_t a = (uint32_t)(pct < 0 ? -pct : pct);
    return (a * (MOTOR_PWM_ARR + 1U)) / 100U;
}

static int16_t clamp_duty(int16_t v)
{
    if (v > MOTOR_DUTY_MAX) {
        return (int16_t)MOTOR_DUTY_MAX;
    }
    if (v < -MOTOR_DUTY_MAX) {
        return (int16_t)(-MOTOR_DUTY_MAX);
    }
    return v;
}

void Motor_Init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = MOTOR_L_IN2_Pin | MOTOR_L_IN1_Pin | MOTOR_R_IN2_Pin | MOTOR_R_IN1_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    s_htim1.Instance = TIM1;
    s_htim1.Init.Prescaler = 0;
    s_htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_htim1.Init.Period = MOTOR_PWM_ARR;
    s_htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_htim1.Init.RepetitionCounter = 0;
    s_htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&s_htim1) != HAL_OK) {
        Error_Handler();
    }

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_4);

    (void)HAL_TIM_PWM_Start(&s_htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&s_htim1, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&s_htim1, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&s_htim1, TIM_CHANNEL_4);

    Motor_Stop();
}

void Motor_Set(int16_t left, int16_t right)
{
    int16_t dl = clamp_duty(left);
    int16_t dr = clamp_duty(right);

    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_2, dl > 0 ? duty_to_ccr(dl) : 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_1, dl < 0 ? duty_to_ccr(dl) : 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_4, dr > 0 ? duty_to_ccr(dr) : 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, dr < 0 ? duty_to_ccr(dr) : 0U);
}

void Motor_Stop(void)
{
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_4, 0U);
}

uint8_t Motor_IsActive(void)
{
    uint8_t cen = ((TIM1->CR1 & TIM_CR1_CEN) != 0U) ? 1U : 0U;
    uint8_t moe = ((TIM1->BDTR & TIM_BDTR_MOE) != 0U) ? 1U : 0U;
    return (uint8_t)(cen & moe);
}

void Motor_GetCompare(uint32_t *ch1, uint32_t *ch2, uint32_t *ch3, uint32_t *ch4)
{
    if (ch1 != 0) { *ch1 = __HAL_TIM_GET_COMPARE(&s_htim1, TIM_CHANNEL_1); }
    if (ch2 != 0) { *ch2 = __HAL_TIM_GET_COMPARE(&s_htim1, TIM_CHANNEL_2); }
    if (ch3 != 0) { *ch3 = __HAL_TIM_GET_COMPARE(&s_htim1, TIM_CHANNEL_3); }
    if (ch4 != 0) { *ch4 = __HAL_TIM_GET_COMPARE(&s_htim1, TIM_CHANNEL_4); }
}
