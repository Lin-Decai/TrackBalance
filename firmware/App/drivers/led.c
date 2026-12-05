#include "led.h"
#include "main.h"

/* 老师板 LED1 接 PC13，经 180Ω 到 3V3，MCU 拉低点亮（低电平有效）。
 * 引脚定义统一用 main.h 的 LED_STATUS_*，避免和 CubeMX 配置各写一份。 */
#define LED_PORT      LED_STATUS_GPIO_Port
#define LED_PIN       LED_STATUS_Pin
#define LED_ACTIVE_LOW 1

/* 软件 PWM：72MHz / 7200 = 10kHz 计数，再 /100 = 100Hz PWM 周期。
 * 100Hz 在视觉暂留之上，低占空比也不会明显闪。 */
#define LED_PWM_TICKS  100U

static LedState s_state = LED_ST_IDLE;
static uint32_t s_state_ms;

/* DWT 周期计数器，用来做不占中断的精确软件 PWM */
static void led_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void led_write(uint8_t on)
{
#if LED_ACTIVE_LOW
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, (on != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

void Led_Init(void)
{
    s_state = LED_ST_IDLE;
    s_state_ms = HAL_GetTick();
    led_dwt_init();
    led_write(0U);
}

void Led_SetState(LedState st)
{
    if (st == s_state) {
        return;
    }
    s_state = st;
    s_state_ms = HAL_GetTick();
}

/* 返回该状态在 t（ms）时刻的目标占空比 0~100。 */
static uint8_t led_duty(uint32_t t)
{
    switch (s_state) {
    case LED_ST_IDLE: {
        /* 呼吸：2 秒一个周期，三角波 0 -> 60 -> 0 */
        uint32_t ph = t % 2000U;
        uint32_t d = (ph < 1000U) ? ph : (2000U - ph);
        return (uint8_t)((d * 60U) / 1000U);
    }
    case LED_ST_BALANCE:
        /* 慢闪 1Hz：亮 300ms */
        return ((t % 1000U) < 300U) ? 60U : 0U;

    case LED_ST_LINE:
        /* 常亮 */
        return 60U;

    case LED_ST_STOPPING:
        /* 快闪 5Hz：亮 100ms */
        return ((t % 200U) < 100U) ? 60U : 0U;

    case LED_ST_FAULT: {
        /* 三短一长：200ms 周期里亮 100ms，连 3 次；然后灭 600ms */
        uint32_t ph = t % 1200U;
        if (ph < 600U) {
            return ((ph % 200U) < 100U) ? 60U : 0U;
        }
        if (ph < 1000U) {
            return 60U;   /* 长亮 400ms */
        }
        return 0U;
    }

    default:
        return 0U;
    }
}

void Led_Poll(void)
{
    uint32_t t = HAL_GetTick() - s_state_ms;
    uint8_t duty = led_duty(t);

    /* DWT 周期计数：72MHz 下每 7200 个周期约 100us，
     * 100 个计数构成 10ms 的 PWM 周期（100Hz）。 */
    uint32_t ph = (uint32_t)((DWT->CYCCNT / 7200U) % LED_PWM_TICKS);

    led_write((ph < (uint32_t)duty) ? 1U : 0U);
}
