#ifndef LED_H
#define LED_H

#include <stdint.h>

/* 板载 LED（PC13，老师板 LED1）状态指示。
 *
 * PC13 是 STM32F103 的特殊脚（只能弱驱动、限速 2MHz），
 * 用不了硬件 PWM，这里用 DWT 周期计数器做软件 PWM（100Hz）。
 *
 * 状态定义见 md/BALANCE_TUNING_GUIDE.md：
 *   待机     呼吸（慢速渐亮渐暗）
 *   平衡中   慢闪 1Hz
 *   循迹中   常亮
 *   停止中   快闪 5Hz
 *   故障     三短一长
 */
typedef enum {
    LED_ST_IDLE = 0,    /* 上电待机 / DISABLE 后 */
    LED_ST_BALANCE,     /* ENABLE 但没跑循迹 */
    LED_ST_LINE,        /* START 循迹运行中 */
    LED_ST_STOPPING,    /* STOP 速度斜坡中 */
    LED_ST_FAULT        /* 保护性停机（倒地 / IMU 掉线 / 堵转） */
} LedState;

void Led_Init(void);
void Led_SetState(LedState st);

/* 高频调用（App_Poll 里每次都调），内部用 DWT 做 100Hz 软件 PWM。 */
void Led_Poll(void);

#endif /* LED_H */
