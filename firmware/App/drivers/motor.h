#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* DRV8833 + TIM1 四路 PWM（PA8~PA11，20kHz）。
 * 输入占空比 -100..100，前进为负。驱动极性和限幅见 app_config.h。 */
void Motor_Init(void);
void Motor_Set(int16_t left, int16_t right);
void Motor_Stop(void);

#endif /* MOTOR_H */
