#include "comm.h"
#include "app_config.h"
#include "attitude.h"
#include "balance.h"
#include "encoder.h"
#include "imu_bmi320.h"
#include "line_track.h"
#include "motor.h"
#include "param.h"
#include "photoelectric.h"
#include "usart.h"
#include <math.h>
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define COMM_RX_CAPACITY 128U
#define COMM_LINE_CAPACITY 64U
#define COMM_TX_CAPACITY 1024U

static uint8_t s_rx_byte;
static uint8_t s_rx_buf[COMM_RX_CAPACITY];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static char s_line[COMM_LINE_CAPACITY];
static uint32_t s_line_len;

/* 发送走环形缓冲 + 中断：一次 GET 约 350 字节，阻塞发送会把 5ms
 * 控制周期卡 30ms 以上，足以让平衡车摔车。 */
static uint8_t s_tx_buf[COMM_TX_CAPACITY];
static volatile uint16_t s_tx_head;
static volatile uint16_t s_tx_tail;
static volatile uint16_t s_tx_len;
static volatile uint8_t s_tx_busy;

void Comm_SendText(const char *text)
{
    uint32_t len = strlen(text);
    for (uint32_t i = 0U; i < len; ++i) {
        uint16_t next = (uint16_t)((s_tx_head + 1U) % COMM_TX_CAPACITY);
        if (next == s_tx_tail) {
            return;   /* 缓冲满就丢，绝不阻塞控制循环 */
        }
        s_tx_buf[s_tx_head] = (uint8_t)text[i];
        s_tx_head = next;
    }
}

static void comm_tx_service(void)
{
    if (s_tx_busy != 0U || s_tx_tail == s_tx_head) {
        return;
    }
    uint16_t chunk = (s_tx_head > s_tx_tail)
                   ? (uint16_t)(s_tx_head - s_tx_tail)
                   : (uint16_t)(COMM_TX_CAPACITY - s_tx_tail);
    s_tx_len = chunk;
    s_tx_busy = 1U;
    if (HAL_UART_Transmit_IT(&huart1, &s_tx_buf[s_tx_tail], chunk) != HAL_OK) {
        s_tx_busy = 0U;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance != USART1) {
        return;
    }
    s_tx_tail = (uint16_t)((s_tx_tail + s_tx_len) % COMM_TX_CAPACITY);
    s_tx_busy = 0U;
}

static void comm_report(uint8_t compact)
{
    const PhotoState *p = Photo_Get();
    const Attitude *a = Attitude_Get();
    const EncoderState *e = Encoder_Get();
    const ImuRaw *imu = Imu_Get();
    const ImuStatus *st = Imu_GetStatus();
    const BalanceOutput *o = Balance_Get();
    uint32_t c1 = 0U, c2 = 0U, c3 = 0U, c4 = 0U;
    char message[256];

    /* 紧凑回执：VG6328A 串口单包最多 255 字节，状态轮询用这一条。
     * PC 端 tools/BalanceCarControl 就是按 STATUS 前缀解析的（键值对，多几个字段不影响）。
     *
     * 字段说明：
     *   EN/WHY     平衡使能 / 退出原因
     *   P/W/GZ     俯仰角(°) / 俯仰角速度(°/s) / 偏航角速度(°/s)
     *   SL/SR      左右轮瞬时速度（counts/10ms）
     *   PL/PR      左右轮输出占空比(%)
     *   IMU/RDY    IMU 初始化码 / 数据就绪
     *   RUN/STA    循迹运行状态(0关 1起步 2运行 3停止) / 循迹状态机(0正常 1丢线)
     *   B/POS/SP   光电原始位图 / 滤波后位置 / 目标速度
     *   STEER      循迹层最终输出（已限幅、已斜坡）
     *   ER         死区处理后的偏差
     *   PP/PD/PY   kp·err / kd·d / kd_yaw·yaw 三份出力，PP+PD+PY = 限幅前的 STEER
     *   GP         1 = 当前处于探头间隙（不计丢线）
     *   LM         当前累计丢线时间(ms)
     *   TUR        转向环输出（差速占空比%）
     *   CFG        当前生效的 kp,kd,kd_yaw,pos_dead（核对"下发配置"是否成功）
     *
     * 为了把单包压在 255 字节以内，这里不输出编码器累计计数 L/R（GET 命令里有）。 */
    if (compact != 0U) {
        const LineStatus *l = Line_Get();
        const LineParams *lp = Line_GetParams();
        int len = snprintf(message, sizeof(message),
                           "STATUS EN=%u WHY=%u P=%.1f W=%.1f GZ=%.1f SL=%d SR=%d "
                           "PL=%d PR=%d IMU=%d RDY=%u RUN=%u STA=%u B=%02X POS=%d SP=%.1f STEER=%.1f "
                           "ER=%.1f PP=%.2f PD=%.2f PY=%.2f PH=%.2f GP=%u LV=%02X LM=%u TUR=%.1f "
                           "CFG=%.3g,%.3g,%.3g,%d\r\n",
                           (unsigned)Balance_IsEnabled(), (unsigned)Balance_GetDisableReason(),
                           (double)a->pitch_deg, (double)a->pitch_rate_dps,
                           /* GZ 与送进循迹层的是同一个值（app_main 里 Line_SetYawRate 的入参），
                            * 用来核对 PY = kd_yaw × GZ。 */
                           (double)Imu_GyrToDps(imu->gz),
                           (int)e->speed_l, (int)e->speed_r,
                           (int)o->left, (int)o->right, st->init_code, (unsigned)imu->ready,
                           (unsigned)l->run_state, (unsigned)l->state, (unsigned)p->mask,
                           (int)l->pos, (double)l->speed, (double)l->steer,
                           (double)l->err,
                           (double)l->p_term, (double)l->d_term, (double)l->y_term,
                           (double)l->h_term,
                           (unsigned)l->gap, (unsigned)l->last_valid_mask,
                           (unsigned)l->lost_ms,
                           (double)o->turn_out,
                           (double)lp->kp, (double)lp->kd, (double)lp->kd_yaw,
                           (int)lp->pos_dead);
        Comm_SendText(len >= 0 && (size_t)len < sizeof(message) ? message : "ERR STATUS length\r\n");
        return;
    }

    (void)snprintf(message, sizeof(message),
                   "PHOTO RAW=%u M=%02X A=%u P=%d LOST=%u S=%lu B=%u%u%u%u%u\r\n",
                   (unsigned)p->raw, (unsigned)p->mask, (unsigned)p->active,
                   (int)p->pos, (unsigned)p->lost,
                   (unsigned long)p->samples,
                   /* B=S1S2S3S4S5，1=压黑线（S1 是车头最左） */
                   (unsigned)((p->mask >> 0U) & 1U),
                   (unsigned)((p->mask >> 1U) & 1U),
                   (unsigned)((p->mask >> 2U) & 1U),
                   (unsigned)((p->mask >> 3U) & 1U),
                   (unsigned)((p->mask >> 4U) & 1U));
    Comm_SendText(message);

    (void)snprintf(message, sizeof(message),
                   "IMU ST=%d ID=0x%02X AD=0x%02X RDY=%u ERR=%lu HAL=%d E=0x%02lX "
                   "BUSY=%u SCL=%u SDA=%u REC=%u\r\n",
                   st->init_code, (unsigned)st->chip_id, (unsigned)st->addr7,
                   (unsigned)imu->ready, (unsigned long)st->read_errors,
                   (int)st->last_status, (unsigned long)st->last_error,
                   (unsigned)st->bus_busy, (unsigned)st->scl,
                   (unsigned)st->sda, (unsigned)st->recoveries);
    Comm_SendText(message);

    (void)snprintf(message, sizeof(message),
                   "IMU A=%d,%d,%d G=%d,%d,%d\r\n",
                   (int)imu->ax, (int)imu->ay, (int)imu->az,
                   (int)imu->gx, (int)imu->gy, (int)imu->gz);
    Comm_SendText(message);

    (void)snprintf(message, sizeof(message),
                   "ATT P=%.1f AX=%.1f AY=%.1f V=%u N=%lu\r\n",
                   (double)a->pitch_deg, (double)a->acc_x_deg,
                   (double)a->acc_y_deg, (unsigned)a->valid,
                   (unsigned long)a->updates);
    Comm_SendText(message);

    (void)snprintf(message, sizeof(message),
                   "ENC L=%ld R=%ld SL=%d SR=%d\r\n",
                   (long)e->count_l, (long)e->count_r,
                   (int)e->speed_l, (int)e->speed_r);
    Comm_SendText(message);

    (void)snprintf(message, sizeof(message),
                   "BAL EN=%u WHY=%u A=%.2f/%.2f/%.2f S=%.2f/%.2f/%.2f "
                   "T=%.2f/%.2f/%.2f Z=%.1f AX=%lu PS=%.0f FA=%.0f "
                   "AO=%.1f GB=%.1f\r\n",
                   (unsigned)Balance_IsEnabled(),
                   (unsigned)Balance_GetDisableReason(),
                   (double)g_params.angle_kp, (double)g_params.angle_ki,
                   (double)g_params.angle_kd,
                   (double)g_params.speed_kp, (double)g_params.speed_ki,
                   (double)g_params.speed_kd,
                   (double)g_params.turn_kp, (double)g_params.turn_ki,
                   (double)g_params.turn_kd,
                   (double)g_params.pitch_zero_deg,
                   (unsigned long)g_params.pitch_axis,
                   (double)g_params.pitch_sign,
                   (double)g_params.fall_angle_deg,
                   (double)g_params.angle_out_offset,
                   (double)g_params.gyro_bias_dps);
    Comm_SendText(message);

    Motor_GetCompare(&c1, &c2, &c3, &c4);
    (void)snprintf(message, sizeof(message),
                   "OUT L=%d R=%d ANG=%.2f SPD=%.2f TUR=%.2f PWM=%lu/%lu/%lu/%lu ACT=%u\r\n",
                   (int)o->left, (int)o->right,
                   (double)o->angle_out, (double)o->speed_out,
                   (double)o->turn_out,
                   (unsigned long)c1, (unsigned long)c2,
                   (unsigned long)c3, (unsigned long)c4,
                   (unsigned)Motor_IsActive());
    Comm_SendText(message);

    {
        const LineStatus *l = Line_Get();
        const LineParams *lp = Line_GetParams();
        (void)snprintf(message, sizeof(message),
                       "LINE EN=%u RUN=%u STA=%u M=%02X P=%d A=%u ST=%.1f SP=%.1f K=%.3f/%.2f\r\n",
                       (unsigned)l->enabled, (unsigned)l->run_state,
                       (unsigned)l->state, (unsigned)l->mask,
                       (int)l->pos, (unsigned)l->active,
                       (double)l->steer, (double)l->speed,
                       (double)lp->kp, (double)lp->kd);
        Comm_SendText(message);
    }
}

/* --------------------------------------------------------------------------
 * 循迹参数表：SET 的名字、类型、字段偏移、允许范围集中在这里。
 * 好处：新增参数只改一行；LINE P 能自动把所有参数打印出来，不会漏。
 * ------------------------------------------------------------------------ */
typedef enum {
    LP_F32 = 0,
    LP_U16,
    LP_U32,
    LP_U8,
    LP_I8,
    LP_I16
} LpType;

typedef struct {
    const char *name;
    LpType      type;
    uint16_t    off;
    float       lo;
    float       hi;
} LpDef;

#define LP_DEF(n, t, f, lo, hi) { n, t, (uint16_t)offsetof(LineParams, f), lo, hi }

static const LpDef kLpDefs[] = {
    /* PD */
    LP_DEF("L_KP",         LP_F32, kp,                 0.0f,  2.0f),
    LP_DEF("L_KD",         LP_F32, kd,                 0.0f,  5.0f),
    LP_DEF("L_KDYAW",     LP_F32, kd_yaw,            -0.5f,  0.5f),
    LP_DEF("L_POSA",       LP_F32, pos_alpha,          0.05f, 1.0f),
    LP_DEF("L_DA",         LP_F32, d_alpha,            0.02f, 1.0f),
    LP_DEF("L_DEAD",       LP_I16, pos_dead,           0.0f,  100.0f),
    /* 输出 */
    LP_DEF("L_STEERMAX",   LP_F32, steer_max,          1.0f,  30.0f),
    LP_DEF("L_RAMP",       LP_F32, steer_ramp,         0.0f,  50.0f),
    /* 速度 */
    LP_DEF("L_BASE",       LP_F32, speed_base,         0.0f,  60.0f),
    LP_DEF("L_STRAIGHT",   LP_F32, speed_straight,     0.0f,  60.0f),
    LP_DEF("L_STRAIGHTMS", LP_U16, straight_ms,        10.0f, 5000.0f),
    /* 丢线 */
    LP_DEF("L_LOSTMS",     LP_U16, lost_ms,            10.0f, 2000.0f),
    LP_DEF("L_SEARCH",     LP_F32, search_steer,       0.0f,  30.0f),
    LP_DEF("L_SEARCHMS",   LP_U16, search_timeout_ms,  100.0f,10000.0f),
    /* 斜坡 */
    LP_DEF("L_STARTMS",    LP_U16, start_ramp_ms,      0.0f,  5000.0f),
    LP_DEF("L_STOPMS",     LP_U16, stop_ramp_ms,       0.0f,  5000.0f),
};

#define LP_COUNT (sizeof(kLpDefs) / sizeof(kLpDefs[0]))

static float lp_get(const LpDef *d)
{
    const uint8_t *base = (const uint8_t *)Line_GetParams();
    switch (d->type) {
    /* 用 memcpy 而不是指针强转：避免严格别名规则下的未定义行为，
     * -O2/-flto 时指针强转读 float 有被优化出错的风险。 */
    case LP_F32: {
        float value;
        memcpy(&value, base + d->off, sizeof(value));
        return value;
    }
    case LP_U16: return (float)*(const uint16_t *)(base + d->off);
    case LP_U32: return (float)*(const uint32_t *)(base + d->off);
    case LP_U8:  return (float)*(const uint8_t *)(base + d->off);
    case LP_I8:  return (float)*(const int8_t *)(base + d->off);
    case LP_I16: return (float)*(const int16_t *)(base + d->off);
    default:     return 0.0f;
    }
}

static uint8_t lp_set(const LpDef *d, float v)
{
    if (v < d->lo || v > d->hi) {
        return 0U;
    }
    uint8_t *base = (uint8_t *)Line_GetParams();
    switch (d->type) {
    case LP_F32: memcpy(base + d->off, &v, sizeof(v)); break;
    case LP_U16: *(uint16_t *)(base + d->off) = (uint16_t)v; break;
    case LP_U32: *(uint32_t *)(base + d->off) = (uint32_t)v; break;
    case LP_U8:  *(uint8_t *)(base + d->off) = (uint8_t)v; break;
    case LP_I8:  *(int8_t *)(base + d->off) = (int8_t)v; break;
    case LP_I16: *(int16_t *)(base + d->off) = (int16_t)v; break;
    default: return 0U;
    }
    return 1U;
}

/* 返回 1 表示这个 key 属于循迹参数（成功或越界都已回复）；0 表示不是。 */
static uint8_t comm_line_set(const char *key, float v)
{
    for (uint32_t i = 0U; i < LP_COUNT; ++i) {
        if (strcmp(key, kLpDefs[i].name) != 0) {
            continue;
        }
        if (lp_set(&kLpDefs[i], v) == 0U) {
            char msg[64];
            (void)snprintf(msg, sizeof(msg), "ERR %s range %.3g..%.3g\r\n",
                           key, (double)kLpDefs[i].lo, (double)kLpDefs[i].hi);
            Comm_SendText(msg);
        } else {
            Comm_SendText("OK SET\r\n");
        }
        return 1U;
    }
    return 0U;
}

/* LINE P：把所有循迹参数按行打印，便于记录旧值/新值。 */
static void comm_line_params(void)
{
    char buf[150];
    uint32_t len = (uint32_t)snprintf(buf, sizeof(buf), "LP ");
    char item[40];

    for (uint32_t i = 0U; i < LP_COUNT; ++i) {
        (void)snprintf(item, sizeof(item), "%s=%.4g ",
                       kLpDefs[i].name, (double)lp_get(&kLpDefs[i]));
        uint32_t item_len = (uint32_t)strlen(item);
        if (len + item_len >= sizeof(buf) - 1U) {
            buf[len] = '\0';
            Comm_SendText(buf);
            Comm_SendText("\r\n");
            len = (uint32_t)snprintf(buf, sizeof(buf), "LP ");
        }
        (void)snprintf(buf + len, sizeof(buf) - len, "%s", item);
        len += item_len;
    }
    if (len > 3U) {
        buf[len] = '\0';
        Comm_SendText(buf);
        Comm_SendText("\r\n");
    }
}

static void comm_set(const char *arg)
{
    char key[20] = {0};
    const char *p = arg;
    uint32_t n = 0U;

    /* newlib-nano 不支持浮点 sscanf，这里用 strtod 手动解析。 */
    while (*p != '\0' && *p != ' ' && n < sizeof(key) - 1U) {
        key[n++] = *p++;
    }
    key[n] = '\0';
    while (*p == ' ') {
        ++p;
    }

    char *end = 0;
    float v = strtod(p, &end);
    /* isfinite：拒绝 nan / inf。nan 能通过所有 < > 比较，
     * 直接塞进 PID 参数会让整个控制环变成 nan 而车还在跑。 */
    if (p == end || *end != '\0' || !isfinite(v)) {
        Comm_SendText("ERR SET KEY VALUE\r\n");
        return;
    }

    if (strcmp(key, "A_KP") == 0) {
        g_params.angle_kp = v;
    } else if (strcmp(key, "A_KI") == 0) {
        g_params.angle_ki = v;
    } else if (strcmp(key, "A_KD") == 0) {
        g_params.angle_kd = v;
    } else if (strcmp(key, "A_OFFSET") == 0) {
        /* 静摩擦补偿（江协的 OutOffset），输出非零时额外叠加的百分比 */
        g_params.angle_out_offset = v;
    } else if (strcmp(key, "A_SOFT") == 0) {
        g_params.angle_out_soft_zone = v;
    } else if (strcmp(key, "A_IMAX") == 0) {
        g_params.angle_integral_max = v;
    } else if (strcmp(key, "S_KP") == 0) {
        g_params.speed_kp = v;
    } else if (strcmp(key, "S_KI") == 0) {
        g_params.speed_ki = v;
    } else if (strcmp(key, "S_KD") == 0) {
        g_params.speed_kd = v;
    } else if (strcmp(key, "S_IMAX") == 0) {
        g_params.speed_integral_max = v;
    } else if (strcmp(key, "TURN") == 0) {
        g_params.turn_kp = v;
    } else if (strcmp(key, "T_KI") == 0) {
        g_params.turn_ki = v;
    } else if (strcmp(key, "T_KD") == 0) {
        g_params.turn_kd = v;
    } else if (strcmp(key, "TSPEED") == 0) {
        g_params.target_speed = v;
    } else if (strcmp(key, "FALL") == 0) {
        if (v < 10.0f || v > 180.0f) {
            Comm_SendText("ERR FALL 10..180\r\n");
            return;
        }
        g_params.fall_angle_deg = v;
    } else if (strcmp(key, "PZERO") == 0) {
        g_params.pitch_zero_deg = v;
    } else if (strcmp(key, "PSIGN") == 0) {
        g_params.pitch_sign = (v < 0.0f) ? -1.0f : 1.0f;
    } else if (strcmp(key, "PAXIS") == 0) {
        g_params.pitch_axis = (v != 0.0f) ? 1U : 0U;
    } else if (comm_line_set(key, v) != 0U) {
        return;
    } else {
        Comm_SendText("ERR key: A_KP/A_KI/A_KD/A_IMAX/A_OFFSET/"
                      "S_KP/S_KI/S_KD/S_IMAX/TURN/T_KI/T_KD/"
                      "TSPEED/FALL/PZERO/PSIGN/PAXIS; "
                      "line params send LINE P\r\n");
        return;
    }
    Comm_SendText("OK SET\r\n");
}

/* PID 可视化回执（PC 端 tools/BalanceCarControl 的「PID 曲线」页用）。
 * T  = 回执时刻
 * V  = 各环是否已开始计算（bit0 角度 / bit1 速度 / bit2 转向）
 * A  = 角度环 目标,实际
 * S  = 速度环 目标,实际
 * D  = 转向环 目标,实际
 * AT = 角度环最后一次更新时刻，ST = 速度环/转向环最后一次更新时刻
 * 时间戳都在同一毫秒基准上，PC 端可以据此把三条曲线对齐。 */
static void comm_pid_report(void)
{
    const BalancePidStatus status = Balance_GetPidStatus();
    char message[144];
    int len = snprintf(message, sizeof(message),
                       "PID T=%lu V=%u A=%.6g,%.6g S=%.6g,%.6g D=%.6g,%.6g AT=%lu ST=%lu\r\n",
                       (unsigned long)HAL_GetTick(), (unsigned)status.valid,
                       (double)status.angle.target, (double)status.angle.actual,
                       (double)status.speed.target, (double)status.speed.actual,
                       (double)status.turn.target, (double)status.turn.actual,
                       (unsigned long)status.angle_ms, (unsigned long)status.speed_ms);
    Comm_SendText(len >= 0 && (size_t)len < sizeof(message) ? message : "ERR PID length\r\n");
}

static uint8_t  s_log_on;
static uint32_t s_log_tick;

static uint8_t s_motor_active;
static uint32_t s_motor_start;
static uint32_t s_motor_hold_ms = MOTOR_PULSE_MS;

static void comm_command(const char *text)
{
    if (strcmp(text, "GET") == 0) {
        comm_report(0U);
    } else if (strcmp(text, "STATUS") == 0) {
        comm_report(1U);
    } else if (strcmp(text, "PID") == 0) {
        comm_pid_report();
    } else if (strcmp(text, "E") == 0 || strcmp(text, "ENABLE") == 0) {
        if (Imu_GetStatus()->init_code < 0 || Imu_Get()->ready == 0U) {
            Comm_SendText("ERR IMU no data, send RECOVER\r\n");
        } else {
            Balance_Enable();
            Comm_SendText("OK ENABLE\r\n");
        }
    } else if (strcmp(text, "D") == 0 || strcmp(text, "DISABLE") == 0) {
        Line_SetEnabled(0U);
        Balance_SetLineMode(0U);
        Balance_Disable();
        Motor_Stop();
        Comm_SendText("OK DISABLE\r\n");
    } else if (strcmp(text, "ZERO") == 0) {
        if (Attitude_Get()->valid == 0U) {
            Comm_SendText("ERR no IMU data\r\n");
        } else {
            Attitude_SetZeroFromNow();
            Comm_SendText("OK ZERO\r\n");
        }
    } else if (strcmp(text, "CALGYRO") == 0) {
        /* 陀螺零偏自校准：车必须静止，约 1 秒后自动完成，结果可用 GET 的 GB= 查看。 */
        if (Attitude_Get()->valid == 0U) {
            Comm_SendText("ERR no IMU data\r\n");
        } else if (Balance_IsEnabled() != 0U) {
            Comm_SendText("ERR DISABLE first\r\n");
        } else {
            Attitude_StartGyroCal();
            Comm_SendText("OK CALGYRO keep still 1s\r\n");
        }
    } else if (strcmp(text, "RECOVER") == 0) {
        Imu_RequestReinit();
        Comm_SendText("OK RECOVER\r\n");
    } else if (strncmp(text, "SET ", 4U) == 0) {
        comm_set(text + 4);
    } else if (strncmp(text, "GO ", 3U) == 0) {
        long ms = strtol(text + 3, NULL, 10);
        if (Line_IsEnabled() != 0U) {
            Comm_SendText("ERR LINE ON, send LINE OFF first\r\n");
        } else if (ms > 0 && ms <= 10000) {
            Balance_StartSpeedTest(g_params.test_speed, (uint32_t)ms);
            Comm_SendText("OK GO\r\n");
        } else {
            Comm_SendText("ERR GO ms=1..10000\r\n");
        }
    } else if (strncmp(text, "TURN ", 5U) == 0) {
        const char *p = text + 5;
        char *end = 0;
        float bias = strtod(p, &end);
        long ms = (end != p) ? strtol(end, &end, 10) : 0;
        if (Line_IsEnabled() != 0U) {
            Comm_SendText("ERR LINE ON, send LINE OFF first\r\n");
        } else if (end != p && *end == '\0' && isfinite(bias) &&
                   ms > 0 && ms <= 10000) {
            Balance_StartTurnTest(bias, (uint32_t)ms);
            Comm_SendText("OK TURN\r\n");
        } else {
            Comm_SendText("ERR TURN bias ms\r\n");
        }
    } else if (strncmp(text, "MOTOR=", 6U) == 0) {
        const char *p = text + 6;
        int which = (*p == 'L') ? 0 : (*p == 'R') ? 1 : (*p == 'B') ? 2 : -1;
        if (which < 0 || p[1] != ':') {
            Comm_SendText("ERR MOTOR=L|R|B:<duty -60..60>[:ms 1..10000]\r\n");
            return;
        }
        char *end = 0;
        long v = strtol(p + 2, &end, 10);
        if (end == p + 2 || (*end != '\0' && *end != ':') ||
            v < -MOTOR_DUTY_MAX || v > MOTOR_DUTY_MAX) {
            Comm_SendText("ERR duty -60..60\r\n");
            return;
        }
        long ms = (long)MOTOR_PULSE_MS;
        if (*end == ':') {
            char *end2 = 0;
            ms = strtol(end + 1, &end2, 10);
            if (end2 == end + 1 || *end2 != '\0' ||
                ms < 1 || ms > (long)MOTOR_PULSE_MAX_MS) {
                Comm_SendText("ERR ms 1..10000\r\n");
                return;
            }
        }
        /* 平衡环使能时每 5ms 会覆盖电机输出，测试前必须先退出，
         * 否则这条命令发出去立刻被冲掉。循迹同理。 */
        Line_SetEnabled(0U);
        Balance_SetLineMode(0U);
        Balance_Disable();
        s_motor_hold_ms = (uint32_t)ms;
        Motor_Set((which != 1) ? (int16_t)v : 0, (which != 0) ? (int16_t)v : 0);
        s_motor_active = 1U;
        s_motor_start = HAL_GetTick();
        char ack[64];
        (void)snprintf(ack, sizeof(ack), "OK MOTOR %s %s %ld%% %ldms\r\n",
                       (which == 0) ? "L" : (which == 1) ? "R" : "B",
                       (v < 0) ? "FWD" : "REV",
                       (long)((v < 0) ? -v : v), ms);
        Comm_SendText(ack);
    } else if (strcmp(text, "START") == 0 || strcmp(text, "RUN") == 0) {
        /* 一条命令完成“使能平衡 + 软起步循迹”，适合比赛发车。 */
        if (Imu_GetStatus()->init_code < 0 || Imu_Get()->ready == 0U) {
            Comm_SendText("ERR IMU no data, send RECOVER\r\n");
        } else if (Line_IsRunning() != 0U) {
            Comm_SendText("ERR already running, STOP first\r\n");
        } else {
            if (Balance_IsEnabled() == 0U) {
                Balance_Enable();
            }
            g_params.target_speed = 0.0f;
            Line_Start(HAL_GetTick());
            Comm_SendText("OK START\r\n");
        }
    } else if (strcmp(text, "STOP") == 0 || strcmp(text, "HALT") == 0) {
        /* 软停车：速度斜坡到 0，然后退出循迹；平衡环保持运行，
         * 所以车会原地直立，而不是 Motor_Stop 后倒下。 */
        g_params.target_speed = 0.0f;
        if (Line_IsRunning() != 0U) {
            Line_Stop(HAL_GetTick());
            Comm_SendText("OK STOP ramping, balance keeps running\r\n");
        } else {
            Balance_SetLineMode(0U);
            Line_SetEnabled(0U);
            Comm_SendText("OK STOP balancing\r\n");
        }
    } else if (strcmp(text, "ESTOP") == 0) {
        /* 紧急停：立即断输出并退出平衡，车会倒，仅用于危险时刻。 */
        Line_SetEnabled(0U);
        Balance_SetLineMode(0U);
        Balance_Disable();
        Motor_Stop();
        Comm_SendText("OK ESTOP motors off\r\n");
    } else if (strcmp(text, "LINE ON") == 0) {
        if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE balance first\r\n");
        } else {
            g_params.target_speed = 0.0f;
            Line_Start(HAL_GetTick());
            Comm_SendText("OK LINE ON\r\n");
        }
    } else if (strcmp(text, "LINE OFF") == 0) {
        if (Line_IsRunning() != 0U) {
            Line_Stop(HAL_GetTick());
            Comm_SendText("OK LINE OFF ramping\r\n");
        } else {
            Balance_SetLineMode(0U);
            Line_SetEnabled(0U);
            Comm_SendText("OK LINE OFF\r\n");
        }
    } else if (strcmp(text, "LINE RESET") == 0) {
        if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE balance first\r\n");
        } else {
            Line_Start(HAL_GetTick());   /* 复位滤波器与状态机，重新软起步 */
            Comm_SendText("OK LINE RESET\r\n");
        }
    } else if (strcmp(text, "LINE P") == 0) {
        comm_line_params();
    } else if (strcmp(text, "LOG ON") == 0) {
        s_log_on = 1U;
        s_log_tick = HAL_GetTick();
        Comm_SendText("OK LOG ON 20Hz L,pos,steer,speed,A\r\n");
    } else if (strcmp(text, "LOG OFF") == 0) {
        s_log_on = 0U;
        Comm_SendText("OK LOG OFF\r\n");
    } else if (strcmp(text, "LINE") == 0) {
        const LineStatus *l = Line_Get();
        char ack[120];
        (void)snprintf(ack, sizeof(ack),
                       "LINE EN=%u RUN=%u STA=%u M=%02X P=%d A=%u ST=%.1f SP=%.1f\r\n",
                       (unsigned)l->enabled, (unsigned)l->run_state,
                       (unsigned)l->state, (unsigned)l->mask,
                       (int)l->pos, (unsigned)l->active,
                       (double)l->steer, (double)l->speed);
        Comm_SendText(ack);
    } else {
        Comm_SendText("HELP: GET|STATUS|PID|E(nable)|D(isable)|START|STOP|ESTOP|ZERO|CALGYRO|"
                      "RECOVER|SET KEY VAL|LINE ON|OFF|RESET|P|"
                      "GO ms|TURN bias ms|MOTOR=L|R|B:duty[:ms]\r\n");
    }
}

void Comm_Init(void)
{
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_line_len = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_len = 0U;
    s_tx_busy = 0U;
    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
    Comm_SendText("BalanceCar ready. HELP for commands.\r\n");
}

void Comm_Poll(void)
{
    comm_tx_service();

    if (s_log_on != 0U &&
        (uint32_t)(HAL_GetTick() - s_log_tick) >= 50U) {
        const LineStatus *l = Line_Get();
        const EncoderState *e = Encoder_Get();
        char msg[72];
        s_log_tick = HAL_GetTick();
        (void)snprintf(msg, sizeof(msg), "L,%d,%d,%.1f,%.1f,%u,%d,%d,%.1f\r\n",
                       (int)l->pos_raw, (int)l->pos,
                       (double)l->steer, (double)l->speed,
                       (unsigned)l->active,
                       (int)e->speed_l, (int)e->speed_r,
                       (double)(Balance_Get()->turn_out));
        Comm_SendText(msg);
    }

    /* MOTOR= 测试脉冲到点自动停。 */
    if (s_motor_active != 0U &&
        (uint32_t)(HAL_GetTick() - s_motor_start) >= s_motor_hold_ms) {
        s_motor_active = 0U;
        Motor_Stop();
    }

    while (s_rx_tail != s_rx_head) {
        uint8_t byte = s_rx_buf[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) % COMM_RX_CAPACITY);

        if (byte == '\r' || byte == '\n') {
            if (s_line_len != 0U) {
                s_line[s_line_len] = '\0';
                comm_command(s_line);
            }
            s_line_len = 0U;
        } else if (byte == '\b' || byte == 127U) {
            if (s_line_len != 0U) {
                --s_line_len;
            }
        } else if (byte >= 32U && byte <= 126U &&
                   s_line_len < COMM_LINE_CAPACITY - 1U) {
            s_line[s_line_len++] = (char)byte;
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance != USART1) {
        return;
    }
    uint16_t next = (uint16_t)((s_rx_head + 1U) % COMM_RX_CAPACITY);
    if (next != s_rx_tail) {
        s_rx_buf[s_rx_head] = s_rx_byte;
        s_rx_head = next;
    }
    (void)HAL_UART_Receive_IT(uart, &s_rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance != USART1) {
        return;
    }
    __HAL_UART_CLEAR_OREFLAG(uart);
    (void)HAL_UART_Receive_IT(uart, &s_rx_byte, 1U);
}
