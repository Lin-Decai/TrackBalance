#include "imu_bmi320.h"
#include "app_config.h"
#include "i2c.h"
#include "main.h"

#define IMU_ADDR7_PRIMARY 0x68U   /* SDO 低 */
#define IMU_ADDR7_ALT     0x69U   /* SDO 高 */

#define IMU_REG_CHIP_ID   0x00U
#define IMU_REG_ACC_X     0x03U
#define IMU_REG_ACC_CONF  0x20U
#define IMU_REG_GYR_CONF  0x21U

#define IMU_ACC_CONF_VAL  0x4008U  /* acc: 100Hz, ±2g, continuous */
#define IMU_GYR_CONF_VAL  0x4028U  /* gyr: 100Hz, ±500°/s, continuous */
#define IMU_EXPECT_CHIP   0x41U

/* 上电等待必须留足：ID 读 NACK 会让传感器一直停在 suspend，输出全 0。 */
#define IMU_BOOT_DELAY_MS 100U
#define IMU_RETRY_MS      1000U
#define IMU_SETTLE_MS     60U
#define IMU_ID_TIMEOUT_MS 20U
#define IMU_READ_TIMEOUT  5U
#define IMU_RECOVER_AFTER 5U   /* 连续失败 5 次复位 I2C */

static ImuRaw s_raw;
static ImuStatus s_status = { IMU_INIT_PENDING, 0U, IMU_ADDR7_PRIMARY,
                              0U, 0, 0U, 0U, 0U, 0U, 0U };
static uint8_t s_addr7 = IMU_ADDR7_PRIMARY;
static uint32_t s_next_retry;
static uint32_t s_settle_until;
static uint8_t s_err_streak;
static uint8_t s_first_init = 1U;

static void imu_gpio_delay(void)
{
    /* 72MHz 下约 2~3us，够慢的软件 I2C 时钟。 */
    for (volatile uint32_t i = 0U; i < 120U; ++i) {
    }
}

/* 从机卡住时 SDA 可能被拉低：9 个 SCL 时钟踢出从机状态机，再补一个 STOP。
 * 不做这一步，一次卡死会让后面所有读取都返回 HAL_BUSY。 */
static void imu_bus_clear(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    imu_gpio_delay();

    for (uint32_t i = 0U; i < 9U; ++i) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        imu_gpio_delay();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        imu_gpio_delay();
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    imu_gpio_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    imu_gpio_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    imu_gpio_delay();
}

static void imu_i2c_reset(void)
{
    HAL_I2C_DeInit(&hi2c1);
    imu_bus_clear();
    MX_I2C1_Init();
    s_status.recoveries++;
}

/* 记录失败时的现场：HAL 状态、错误码、BUSY 标志、两根线的空闲电平。 */
static void imu_capture_fault(void)
{
    s_status.last_error = HAL_I2C_GetError(&hi2c1);
    s_status.bus_busy = (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET) ? 1U : 0U;
    s_status.scl = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_SET) ? 1U : 0U;
    s_status.sda = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) ? 1U : 0U;
}

/* 读 CHIP_ID；返回 0 表示这次事务成功（不论 ID 值是否等于 0x41）。 */
static int imu_read_id(uint8_t addr7, uint8_t *out_id)
{
    uint8_t b[4] = {0};
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr7 << 1U),
                                            IMU_REG_CHIP_ID, I2C_MEMADD_SIZE_8BIT,
                                            b, 4U, IMU_ID_TIMEOUT_MS);
    s_status.last_status = (int8_t)st;
    if (st != HAL_OK) {
        return -1;
    }
    *out_id = b[2];
    return 0;
}

static int imu_write_reg16(uint8_t reg, uint16_t value)
{
    uint8_t buf[2];
    buf[0] = (uint8_t)(value & 0xFFU);        /* 低字节先 */
    buf[1] = (uint8_t)((value >> 8) & 0xFFU);
    return (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(s_addr7 << 1U), reg,
                              I2C_MEMADD_SIZE_8BIT, buf, 2U, IMU_ID_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

int Imu_Init(void)
{
    uint8_t id = 0U;

    s_raw.ready = 0U;
    s_err_streak = 0U;

    if (s_first_init != 0U) {
        s_first_init = 0U;
        HAL_Delay(IMU_BOOT_DELAY_MS);   /* 只在启动时等，重试路径不阻塞 */
    } else {
        imu_i2c_reset();                /* 每次重试都从干净的 I2C 外设开始 */
    }

    if (imu_read_id(s_addr7, &id) != 0) {
        /* 复位时若正打断了一次 I2C 传输，从机会把 SDA 拽死在低电平，
         * 这时只有 9 个时钟能救回来。现场：BUSY=1 SDA=0 HAL=TIMEOUT。 */
        imu_capture_fault();
        imu_i2c_reset();
        if (imu_read_id(s_addr7, &id) != 0) {
            /* SDO 电平可能与图纸不一致，换 0x69 再试一次。 */
            if (s_addr7 != IMU_ADDR7_ALT && imu_read_id(IMU_ADDR7_ALT, &id) == 0) {
                s_addr7 = IMU_ADDR7_ALT;
            } else {
                imu_capture_fault();
                s_status.addr7 = s_addr7;
                s_status.init_code = IMU_INIT_ERR_ID;
                s_next_retry = HAL_GetTick() + IMU_RETRY_MS;
                return IMU_INIT_ERR_ID;
            }
        }
    }

    s_status.addr7 = s_addr7;
    s_status.chip_id = id;
    /* 通了就清掉上一次的故障快照，避免 GET 里显示过期错误码。 */
    s_status.last_error = 0U;
    s_status.bus_busy = 0U;
    s_status.scl = 1U;
    s_status.sda = 1U;

    /* ID 不符只记录不阻断：部分批次/兼容件 ID 不同，仍按同一套寄存器配置。 */
    if (imu_write_reg16(IMU_REG_ACC_CONF, IMU_ACC_CONF_VAL) != 0 ||
        imu_write_reg16(IMU_REG_GYR_CONF, IMU_GYR_CONF_VAL) != 0) {
        imu_capture_fault();
        s_status.init_code = IMU_INIT_ERR_CONF;
        s_next_retry = HAL_GetTick() + IMU_RETRY_MS;
        return IMU_INIT_ERR_CONF;
    }

    s_settle_until = HAL_GetTick() + IMU_SETTLE_MS;
    s_status.init_code = (id == IMU_EXPECT_CHIP) ? 0 : 1;
    return s_status.init_code;
}

void Imu_Task(uint32_t now_ms)
{
    if (s_status.init_code < 0 && (int32_t)(now_ms - s_next_retry) >= 0) {
        (void)Imu_Init();
    }
}

void Imu_RequestReinit(void)
{
    s_status.init_code = IMU_INIT_PENDING;
    s_next_retry = HAL_GetTick();
}

int Imu_Update(void)
{
    uint8_t b[16] = {0};

    if (s_status.init_code < 0 ||
        (int32_t)(HAL_GetTick() - s_settle_until) < 0) {
        s_raw.ready = 0U;
        return -1;
    }

    /* 7 个 16 位寄存器 = 14 字节，加 2 个 dummy。 */
    if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(s_addr7 << 1U), IMU_REG_ACC_X,
                         I2C_MEMADD_SIZE_8BIT, b, 16U, IMU_READ_TIMEOUT) != HAL_OK) {
        s_raw.ready = 0U;
        s_status.read_errors++;
        if (++s_err_streak >= IMU_RECOVER_AFTER) {
            s_err_streak = 0U;
            imu_i2c_reset();
            s_status.init_code = IMU_INIT_ERR_BUS;
            s_next_retry = HAL_GetTick() + IMU_RETRY_MS;
        }
        return -1;
    }

    s_err_streak = 0U;
    s_raw.ax = (int16_t)((uint16_t)b[2] | ((uint16_t)b[3] << 8));
    s_raw.ay = (int16_t)((uint16_t)b[4] | ((uint16_t)b[5] << 8));
    s_raw.az = (int16_t)((uint16_t)b[6] | ((uint16_t)b[7] << 8));
    s_raw.gx = (int16_t)((uint16_t)b[8] | ((uint16_t)b[9] << 8));
    s_raw.gy = (int16_t)((uint16_t)b[10] | ((uint16_t)b[11] << 8));
    s_raw.gz = (int16_t)((uint16_t)b[12] | ((uint16_t)b[13] << 8));
    s_raw.temp = (int16_t)((uint16_t)b[14] | ((uint16_t)b[15] << 8));
    s_raw.ready = 1U;
    return 0;
}

const ImuRaw *Imu_Get(void)
{
    return &s_raw;
}

const ImuStatus *Imu_GetStatus(void)
{
    return &s_status;
}

float Imu_AccToG(int16_t raw)
{
    return (float)raw / 16384.0f;
}

float Imu_GyrToDps(int16_t raw)
{
    return (float)raw / 65.6f;
}
