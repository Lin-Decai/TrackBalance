#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* 这里只放硬件常量。可调参数全部在 param.c。 */

/* ===== 电机 / DRV8833 ===== */
#define MOTOR_PWM_ARR        3599U   /* TIM1 20kHz @72MHz */
/* 2026-11-17：60% 上限把控制区间压到只有 10%（静摩擦门槛约 50%），放开到 100%。
 * 电机额定 12V、本车 7.7V，100% 占空比只有额定电压的 64%，不存在超压。 */
#define MOTOR_DUTY_MAX       100     /* 输出限幅 % */
#define MOTOR_PULSE_MS       300U    /* MOTOR= 测试自动停（默认时长） */
#define MOTOR_PULSE_MAX_MS   10000U  /* MOTOR= 允许的最长单次驱动 */

/* ===== 速度环降频 =====
 * 江协的参考程序：TIM1 中断 1 kHz，角度环每 10 次（10ms/100Hz），
 * 速度环每 50 次（50ms/20Hz），内环:外环 = 5:1。
 * 本工程原来两个环都跑 5ms（1:1），外环和内环同速会互相打架，
 * 表现就是速度环一加上去就高频震荡。这里按 1:10 降频（5ms x 10 = 50ms）。 */
#define SPEED_LOOP_DIVIDER   5U    /* 角度环 10ms x 5 = 50ms = 20Hz */

/* ===== IMU (BMI320) ===== */
#define IMU_I2C_ADDR7        0x68U
#define APP_IMU_STALL_MS     100U    /* 无有效数据超过该时间就停机 */

/* ===== 安全保护 =====
 * 1 = 倾角超过 fall_angle_deg 时自动退出平衡并停机（正式运行必须为 1）
 * 0 = 关闭倒地保护，仅供直立环调参期临时使用。 */
#define APP_FALL_PROTECT     1U

/* ===== 上电自动进入平衡 =====
 * 1 = 上电后 IMU 数据有效且延时到点，自动 Balance_Enable()，不再需要蓝牙 ENABLE。
 *    零点来自 param.c 的 pitch_zero_deg（固定值），不依赖上电时的姿态。
 * 0 = 必须蓝牙发 ENABLE 才启动。
 * ⚠️ 置 1 后一上电电机就会出力，上电前必须把车扶正、周围留出空间。 */
#define APP_AUTO_START         0U
#define APP_AUTO_START_DELAY_MS 1500U

/* ===== 堵转/过载保护 =====
 * 本板 AISEN/BISEN 接地、nFAULT 未接 MCU，**没有电流采样**，
 * 做不了真正的电流限流。这里用编码器做「有输出无转速」的堵转判定：
 * 输出 >= MOTOR_STALL_DUTY% 且两轮转速都 <= MOTOR_STALL_SPEED 持续
 * MOTOR_STALL_MS 毫秒 -> 判定堵转，退出平衡并停机。
 * 阈值取 55% 是因为实测 40% 带不动静止的轮子，取低了会误报。 */
#define APP_STALL_PROTECT      1U
/* 阈值必须和 MOTOR_DUTY_MAX 拉开距离：静摩擦门槛约 50%，
 * 取 85% 才不会把"起步瞬间没动"误判成堵转。 */
#define MOTOR_STALL_DUTY       85
#define MOTOR_STALL_SPEED      3      /* counts/周期，5ms 周期下约等于静止 */
#define MOTOR_STALL_MS         800U

/* ===== 光电 (五路平行) ===== */
#define PHOTO_COUNT          5U

#endif /* APP_CONFIG_H */
