#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* DRV8833 + TIM1 四路 PWM（PA8~PA11，20kHz）。
 * 输入占空比 -100..100，内部按 MOTOR_DUTY_MAX 限幅。 */
void Motor_Init(void);
void Motor_Set(int16_t left, int16_t right);
void Motor_Stop(void);

/* 读回 TIM1 四路 CCR，用于确认输出真的写进了定时器（调试用）。 */
void Motor_GetCompare(uint32_t *ch1, uint32_t *ch2, uint32_t *ch3, uint32_t *ch4);

/* 1 = 计数器在跑且主输出(MOE)已开，即引脚确实在输出 PWM。
 * 若 CCR 非 0 而这里返回 0，问题在定时器配置；返回 1 且电机不转则是硬件侧。 */
uint8_t Motor_IsActive(void);

#endif /* MOTOR_H */
