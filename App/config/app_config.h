#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* 这里只放硬件常量。可调参数全部在 param.c。 */

/* ===== 电机 / DRV8833 ===== */
#define MOTOR_PWM_ARR        3599U   /* TIM1 20kHz @72MHz */
/* 2026-11-17：60% 上限把控制区间压到只有 10%（静摩擦门槛约 50%），放开到 100%。
 * 电机额定 12V、本车 7.7V，100% 占空比只有额定电压的 64%，不存在超压。 */
#define MOTOR_DUTY_MAX       100     /* 输出限幅 % */

/* 新车按恢复后的车头定义左右：左轮接 CN2，右轮接 CN1。
 * 架空实测两侧负指令均后转，交换各自 PWM 极性。 */
#define MOTOR_L_POLARITY     (-1)
#define MOTOR_R_POLARITY     (-1)
/* 手动后拨实测两侧累计计数均增加，翻转反馈使前进为正。 */
#define ENCODER_L_POLARITY   (+1)
#define ENCODER_R_POLARITY   (-1)

/* ===== 速度环降频 =====
 * 角度环 10ms（100Hz），速度环每 5 个控制拍更新一次（50ms/20Hz），
 * 内环:外环 = 5:1。两环同频会互相打架，表现为速度环一加就高频震荡。 */
#define SPEED_LOOP_DIVIDER   5U    /* 角度环 10ms x 5 = 50ms = 20Hz */

/* ===== IMU (BMI320) ===== */
#define APP_IMU_STALL_MS     100U    /* 无有效数据超过该时间就停机 */

/* ===== 安全保护 =====
 * 1 = 倾角超过 fall_angle_deg 时自动退出平衡并停机（正式运行必须为 1）
 * 0 = 关闭倒地保护，仅供直立环调参期临时使用。 */
#define APP_FALL_PROTECT     1U

/* ===== 上电自动进入平衡 =====
 * 1 = 上电后 IMU 数据有效且延时到点，自动 Balance_Enable()，不再需要蓝牙 ENABLE。
 *    零点来自 param.c 的 pitch_zero_deg（固定值），不依赖上电时的姿态。
 * 0 = 必须蓝牙发 ENABLE 才启动。
 * 置 1 后一上电电机就会出力，上电前必须把车扶正、周围留出空间。 */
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
#define MOTOR_STALL_SPEED      3      /* counts/控制周期，10ms 周期下约等于静止 */
#define MOTOR_STALL_MS         800U
/* 单侧一直不转（另一侧在转、这一侧被要求出力）持续多久判故障。
 * 编码器失效和单侧轮子顶死对上层是同一现象，统一按堵转处理。 */
#define MOTOR_ONE_SIDE_MS      800U
/* 「要它走却走不动」持续多久判故障。
 * 实测车顶住时角度环只给到 ~50% 占空比，够不到上面的 85% 门槛，
 * 所以单独一条判据：目标速度 ≥3 计数/10ms 而两轮都 ≤1 持续这么久。
 * 取 2000ms：起步斜坡 600ms + 正常起步 <500ms，留足余量避免误判。 */
#define MOTOR_NOMOVE_MS        2000U

#endif /* APP_CONFIG_H */
