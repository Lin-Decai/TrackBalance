#include "motor.h"
#include "app_config.h"
#include "main.h"

/* 板上的 CN1 用 PA8/PA9（TIM1_CH1/CH2），接车体右轮。
 * 板上的 CN2 用 PA10/PA11（TIM1_CH3/CH4），接车体左轮。
 * DRV8833: IN1=PWM & IN2=0 一侧；IN1=0 & IN2=PWM 另一侧；00=滑行。
 * 上层负占空比表示前进，实际通道由硬件极性决定。 */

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
    int32_t dl = MOTOR_L_POLARITY * clamp_duty(left);
    int32_t dr = MOTOR_R_POLARITY * clamp_duty(right);

    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_2, dr > 0 ? duty_to_ccr(dr) : 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_1, dr < 0 ? duty_to_ccr(dr) : 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_4, dl > 0 ? duty_to_ccr(dl) : 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, dl < 0 ? duty_to_ccr(dl) : 0U);
}

void Motor_Stop(void)
{
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&s_htim1, TIM_CHANNEL_4, 0U);
}
