#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* DRV8833 + TIM1 四路 PWM（PA8~PA11，20kHz）。
 * 输入占空比 -100..100，内部按 MOTOR_DUTY_MAX 限幅。 */
void Motor_Init(void);
void Motor_Set(int16_t left, int16_t right);
void Motor_Stop(void);

#endif /* MOTOR_H */
