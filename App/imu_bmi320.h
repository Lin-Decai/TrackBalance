#ifndef IMU_BMI320_H
#define IMU_BMI320_H

#include <stdint.h>

/* BMI320（I2C1，地址 0x68）。
 * CHIP_ID=0x00（低字节 0x41）；ACC 0x03 起、GYR 0x09 起，16 位小端；
 * I2C 读操作前有 2 个 dummy 字节。 */
typedef struct {
    int16_t ax;     /* ±2g 量程，16384 LSB/g */
    int16_t ay;
    int16_t az;
    int16_t gx;     /* ±500°/s 量程，65.6 LSB/(°/s) */
    int16_t gy;
    int16_t gz;
    int16_t temp;
    uint8_t ready;  /* 最近一次读取成功 */
} ImuRaw;

/* 初始化码：>=0 已配置；<0 未配置（周期读取会被拒绝）。 */
#define IMU_INIT_PENDING      (-100)
#define IMU_INIT_ERR_ID       (-1)
#define IMU_INIT_ERR_CONF     (-2)
#define IMU_INIT_ERR_BUS      (-3)

/* 最近一次 I2C 事务的故障快照，用于区分“没应答 / 总线卡死 / 引脚被拉低”。 */
typedef struct {
    int      init_code;    /* 见上；1 = 已配置但 CHIP_ID 与 0x41 不符 */
    uint8_t  chip_id;
    uint8_t  addr7;        /* 实际应答的从机地址（0x68 或 0x69） */
    uint32_t read_errors;
    int8_t   last_status;  /* HAL 返回值：1=ERROR 2=BUSY 3=TIMEOUT */
    uint32_t last_error;   /* HAL_I2C_GetError 位掩码 */
    uint8_t  bus_busy;     /* SR2 BUSY 标志 */
    uint8_t  scl;          /* PB8 空闲电平 */
    uint8_t  sda;          /* PB9 空闲电平 */
    uint16_t recoveries;
} ImuStatus;

/* 启动时调用一次（含上电等待）；失败后由 Imu_Task 定时重试。 */
int Imu_Init(void);

/* 控制周期里调用：初始化失败时每 1s 自动重试，不阻塞。 */
void Imu_Task(uint32_t now_ms);

/* 读取一帧；初始化未完成时返回负值并把 ready 清 0。 */
int Imu_Update(void);

/* 强制重新初始化（蓝牙 RECOVER）。 */
void Imu_RequestReinit(void);

const ImuRaw *Imu_Get(void);
const ImuStatus *Imu_GetStatus(void);

float Imu_AccToG(int16_t raw);
float Imu_GyrToDps(int16_t raw);

#endif /* IMU_BMI320_H */
