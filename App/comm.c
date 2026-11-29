#include "comm.h"
#include "app_config.h"
#include "attitude.h"
#include "balance.h"
#include "encoder.h"
#include "imu_bmi320.h"
#include "line_track.h"
#include "map_track.h"
#include "motor.h"
#include "param.h"
#include "photoelectric.h"
#include "settings.h"
#include "usart.h"
#include <math.h>
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define COMM_RX_CAPACITY 128U
#define COMM_LINE_CAPACITY 64U

/* MOTOR= 台架测试的脉冲时长。原 app_config.h 的 MOTOR_PULSE_MS 已随清理删除。 */
#define MOTOR_TEST_MS 300U
#define COMM_TX_CAPACITY 1024U

static uint8_t s_rx_byte;
static uint8_t s_rx_buf[COMM_RX_CAPACITY];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static char s_line[COMM_LINE_CAPACITY];
static uint32_t s_line_len;

/* 发送走环形缓冲 + 中断：一帧 STATUS 约 230 字节，阻塞发送会卡住控制周期。 */
static uint8_t s_tx_buf[COMM_TX_CAPACITY];
static volatile uint16_t s_tx_head;
static volatile uint16_t s_tx_tail;
static volatile uint16_t s_tx_len;
static volatile uint8_t s_tx_busy;

void Comm_SendText(const char *text)
{
    uint32_t len = strlen(text);
    uint16_t used = (s_tx_head >= s_tx_tail)
                  ? (uint16_t)(s_tx_head - s_tx_tail)
                  : (uint16_t)(COMM_TX_CAPACITY - s_tx_tail + s_tx_head);
    /* 缓冲不够就整行丢弃，避免把一行截成两半。 */
    if (len > (uint32_t)(COMM_TX_CAPACITY - 1U - used)) {
        return;
    }
    for (uint32_t i = 0U; i < len; ++i) {
        uint16_t next = (uint16_t)((s_tx_head + 1U) % COMM_TX_CAPACITY);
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

/* --------------------------------------------------------------------------
 * 状态回执：单行紧凑格式，给上位机轮询。 */
static void comm_report(void)
{
    const PhotoState *p = Photo_Get();
    const Attitude *a = Attitude_Get();
    const EncoderState *e = Encoder_Get();
    const ImuRaw *imu = Imu_Get();
    const ImuStatus *st = Imu_GetStatus();
    const BalanceOutput *o = Balance_Get();
    const LineStatus *l = Line_Get();
    const LineParams *lp = Line_GetParams();
    char message[256];

    int len = snprintf(message, sizeof(message),
        "STATUS EN=%u WHY=%u RUN=%u STA=%u "
        "B=%02X LV=%02X GP=%u LM=%u POS=%d SP=%.1f "
        "STEER=%.1f ER=%.1f PP=%.2f PD=%.2f PY=%.2f PH=%.2f "
        "GZ=%.1f HD=%.1f P=%.1f "
        "TUR=%.1f SL=%d SR=%d PL=%d PR=%d "
        "RC=%u OF=%u RG=%u BK=%u IMU=%d CFG=%.3g,%.3g,%.3g,%d\r\n",
        (unsigned)Balance_IsEnabled(), (unsigned)Balance_GetDisableReason(),
        /* RUN 统一表示"车是否在跑"：地图模式下取地图的运行状态，
         * 否则取循迹层的。这样上位机不必区分两套状态。 */
        (Map_GetMode() != MAP_OFF) ? ((Map_IsRunning() != 0U) ? 2U : 0U)
                                   : (unsigned)l->run_state,
        (unsigned)l->state,
        (unsigned)p->mask, (unsigned)l->last_valid_mask,
        (unsigned)l->gap, (unsigned)l->lost_ms,
        /* 地图模式下 STEER/SP 报地图真正在用的值，否则看循迹层的。
         * 原来无论什么模式都报循迹层，地图跑起来时这两列是无效数据。 */
        (int)l->pos,
        (double)(((Map_GetMode() != MAP_OFF) && (Map_IsRunning() != 0U))
                 ? Map_Get()->speed : l->speed),
        (double)(((Map_GetMode() != MAP_OFF) && (Map_IsRunning() != 0U))
                 ? Map_Get()->steer : l->steer),
        (double)l->err,
        (double)l->p_term, (double)l->d_term,
        (double)l->y_term, (double)l->h_term,
        (double)Imu_GyrToDps(imu->gz), (double)l->head_deg, (double)a->pitch_deg,
        (double)o->turn_out,
        (int)e->speed_l, (int)e->speed_r, (int)o->left, (int)o->right,
        (unsigned)l->recover_ms, (unsigned)l->off_ms, (unsigned)l->ring,
        /* BK = 地图「车头朝向与路径不符」标志。原来只有 MAP 里有 BLK，
         * STATUS 看不到，发车后 SP=0 时无法一眼判断是它挡住了。 */
        (unsigned)((Map_GetMode() != MAP_OFF) ? Map_Get()->blocked : 0U),
        st->init_code,
        (double)lp->kp, (double)lp->kd, (double)lp->kd_yaw, (int)lp->pos_dead);
    Comm_SendText(len >= 0 && (size_t)len < sizeof(message)
                  ? message : "ERR STATUS length\r\n");
}

/* --------------------------------------------------------------------------
 * 循迹参数表：SET 的名字、类型、字段偏移、允许范围集中在这里。
 * 好处：新增参数只改一行，SET 的越界检查和类型转换都集中处理。
 * ------------------------------------------------------------------------ */
typedef enum {
    LP_F32 = 0,
    LP_U16,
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
    /* 丢线 */
    LP_DEF("L_LOSTMS",     LP_U16, lost_ms,            10.0f, 2000.0f),
    LP_DEF("L_SEARCH",     LP_F32, search_steer,       0.0f,  30.0f),
    LP_DEF("L_SEARCHMS",   LP_U16, search_timeout_ms,  100.0f,10000.0f),
    /* 丢线掉头与急弯误触发 */
    LP_DEF("L_FLIPSHARP",  LP_F32, flip_sharp_deg,     20.0f,  300.0f),
    LP_DEF("L_FLIPGENTLE", LP_F32, flip_gentle_deg,    20.0f,  300.0f),
    LP_DEF("L_SHARPCANCEL",LP_U16, sharp_cancel_ms,     0.0f,  2000.0f),
    /* 斜坡 */
    LP_DEF("L_STARTMS",    LP_U16, start_ramp_ms,      0.0f,  5000.0f),
    LP_DEF("L_STOPMS",     LP_U16, stop_ramp_ms,       0.0f,  5000.0f),
};

#define LP_COUNT (sizeof(kLpDefs) / sizeof(kLpDefs[0]))

static float lp_get(const LpDef *d)
{
    const uint8_t *base = (const uint8_t *)Line_GetParams();
    switch (d->type) {
    /* 用 memcpy 而不是指针强转：避免严格别名规则下的未定义行为。 */
    case LP_F32: {
        float value;
        memcpy(&value, base + d->off, sizeof(value));
        return value;
    }
    case LP_U16: return (float)*(const uint16_t *)(base + d->off);
    case LP_I16: return (float)*(const int16_t *)(base + d->off);
    default:     return 0.0f;
    }
}

/* LINE P：把所有循迹参数按行打印，便于记录旧值/新值。
 * 上位机 tools/BluetoothConsole 读取当前参数用的就是这条。 */
static void comm_line_params(void)
{
    char buf[150];
    uint32_t len = (uint32_t)snprintf(buf, sizeof(buf), "LP ");
    char item[40];

    for (uint32_t i = 0U; i < LP_COUNT; ++i) {
        (void)snprintf(item, sizeof(item), "%s=%.4g ",
                       kLpDefs[i].name, (double)lp_get(&kLpDefs[i]));
        uint32_t item_len = (uint32_t)strlen(item);
        if (len + item_len >= (sizeof(buf) - 1U)) {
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


static uint8_t lp_set(const LpDef *d, float v)
{
    if (v < d->lo || v > d->hi) {
        return 0U;
    }
    if (d->type != LP_F32 && v != (float)(int32_t)v) {
        return 0U;
    }
    uint8_t *base = (uint8_t *)Line_GetParams();
    switch (d->type) {
    case LP_F32: memcpy(base + d->off, &v, sizeof(v)); break;
    case LP_U16: *(uint16_t *)(base + d->off) = (uint16_t)v; break;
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


/* 极简浮点解析：[-+]digits[.digits]。
 * 不用 strtod / atof —— 它们会把 _strtod_l + __gethex 拉进来（约 4KB），
 * 而这个工程 Flash 常年卡在 99%。这里只有几十字节，够解析调参量。
 * 返回解析结束的位置；一个字符都没解析就返回原指针。 */
static const char *parse_float(const char *s, float *out)
{
    const char *p = s;
    float sign = 1.0f;
    float v = 0.0f;
    float frac = 0.1f;
    uint8_t any = 0U;

    while ((*p == ' ') || (*p == '\t')) {
        ++p;
    }
    if (*p == '-') {
        sign = -1.0f;
        ++p;
    } else if (*p == '+') {
        ++p;
    }
    while ((*p >= '0') && (*p <= '9')) {
        v = (v * 10.0f) + (float)(*p - '0');
        ++p;
        any = 1U;
    }
    if (*p == '.') {
        ++p;
        while ((*p >= '0') && (*p <= '9')) {
            v += frac * (float)(*p - '0');
            frac *= 0.1f;
            ++p;
            any = 1U;
        }
    }
    /* 指数：JS 的 String(1e-7) 就是 "1e-7"，控制台直接下发，
     * 不支持的话这类小增益会被判成"格式错误"。 */
    if ((any != 0U) && ((*p == 'e') || (*p == 'E'))) {
        const char *q = p + 1U;
        uint8_t eneg = 0U;
        uint8_t edig = 0U;
        uint8_t e = 0U;

        if (*q == '-') {
            eneg = 1U;
            ++q;
        } else if (*q == '+') {
            ++q;
        }
        while ((*q >= '0') && (*q <= '9') && (e < 30U)) {
            e = (uint8_t)((e * 10U) + (uint8_t)(*q - '0'));
            ++q;
            edig = 1U;
        }
        if (edig != 0U) {
            while (e > 0U) {
                v = (eneg != 0U) ? (v * 0.1f) : (v * 10.0f);
                --e;
            }
            p = q;
        }
    }

    if (any == 0U) {
        return s;
    }
    *out = v * sign;
    return p;
}

static void comm_set(const char *arg)
{
    char key[20] = {0};
    const char *p = arg;
    const char *end;
    uint32_t n = 0U;
    float v;

    while (*p == ' ') {
        ++p;
    }

    while (*p != '\0' && *p != ' ' && n < sizeof(key) - 1U) {
        key[n++] = *p++;
    }
    key[n] = '\0';
    while (*p == ' ') {
        ++p;
    }

    /* 自己解析浮点，不用 strtod —— newlib 的 strtod 会连带拉进
     * _strtod_l + __gethex 约 4KB，Flash 只剩几十字节时付不起。
     * 必须整串都解析掉：`SET M_KPOS 0.2xyz` 要拒绝；
     * nan / inf 也进不来，解析器只认 + - 数字 小数点。 */
    v = 0.0f;
    end = parse_float(p, &v);
    if ((end == p) || (*end != '\0')) {
        Comm_SendText("ERR SET KEY VALUE\r\n");
        return;
    }

    /* IMU 安装零点和轴向标定不能在不平衡时改。 */
    if (Balance_IsEnabled() != 0U &&
        (strcmp(key, "PZERO") == 0 || strcmp(key, "PSIGN") == 0 ||
         strcmp(key, "PAXIS") == 0)) {
        Comm_SendText("ERR DISABLE first\r\n");
        return;
    }

    /* 三环增益只接受有限的正值，避免负 Kp 把直立环变成正反馈。 */
    if ((strncmp(key, "A_", 2U) == 0 || strncmp(key, "S_", 2U) == 0 ||
         strncmp(key, "T_", 2U) == 0 || strcmp(key, "TURN") == 0) &&
        (v < 0.0f || v > 1000.0f)) {
        Comm_SendText("ERR gain range\r\n");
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
    } else if (strcmp(key, "S_MAX") == 0) {
        /* 速度环输出（目标倾角）限幅。±20 度对这台车太大：
         * 一点速度误差就让车前后甩 15 度以上，实测会失控。
         * 8~10 度足够加速，也留得住平衡。 */
        if (v < 1.0f || v > 30.0f) {
            Comm_SendText("ERR S_MAX 1..30\r\n");
            return;
        }
        g_params.speed_out_max = v;
    } else if (strcmp(key, "POS_KP") == 0) {
        g_params.pos_kp = v;
    } else if (strcmp(key, "POS_KD") == 0) {
        g_params.pos_kd = v;
    } else if (strcmp(key, "S_IMAX") == 0) {
        g_params.speed_integral_max = v;
    } else if (strcmp(key, "TURN") == 0) {
        g_params.turn_kp = v;
    } else if (strcmp(key, "T_IMAX") == 0) {
        g_params.turn_integral_max = v;
    } else if (strcmp(key, "T_MAX") == 0) {
        if (v < 1.0f || v > 100.0f) {
            Comm_SendText("ERR T_MAX 1..100\r\n");
            return;
        }
        g_params.turn_out_max = v;
    } else if (strcmp(key, "T_KI") == 0) {
        g_params.turn_ki = v;
    } else if (strcmp(key, "T_KD") == 0) {
        g_params.turn_kd = v;
    } else if (strcmp(key, "M_CPM") == 0) {
        if (v < 0.5f || v > 200.0f) {
            Comm_SendText("ERR M_CPM 0.5..200\r\n");
            return;
        }
        g_params.map_cpm = v;
    } else if (strcmp(key, "R_SPEED") == 0) {
        g_params.ring_speed = v;
    } else if (strcmp(key, "R_STRAIGHT") == 0) {
        if (v < 0.0f || v > 10000.0f) {
            Comm_SendText("ERR R_STRAIGHT 0..10000 ms\r\n");
            return;
        }
        g_params.ring_straight_ms = (uint32_t)v;
    } else if (strcmp(key, "R_RADIUS") == 0) {
        if (v < 100.0f || v > 800.0f) {
            Comm_SendText("ERR R_RADIUS 100..800\r\n");
            return;
        }
        g_params.ring_radius_mm = v;
    } else if (strcmp(key, "R_COOL") == 0) {
        /* 单位是毫秒：出环后多久才允许再次识别环岛 */
        if (v < 0.0f || v > 120000.0f) {
            Comm_SendText("ERR R_COOL 0..120000 ms\r\n");
            return;
        }
        g_params.ring_cool_ms = (uint32_t)v;
    } else if (strcmp(key, "R_TMO") == 0) {
        if (v < 2000.0f || v > 60000.0f) {
            Comm_SendText("ERR R_TMO 2000..60000\r\n");
            return;
        }
        g_params.ring_timeout_ms = (uint32_t)v;
    } else if (strcmp(key, "M_KPOSE") == 0) {
        /* 位姿修正增益：混合模式下用光电横向偏差修正地图位姿 */
        if (v < 0.0f || v > 2.0f) {
            Comm_SendText("ERR M_KPOSE 0..2\r\n");
            return;
        }
        g_params.map_kpose = v;
    } else if (strcmp(key, "M_KYAW") == 0) {
        if (v < 0.0f || v > 0.5f) {
            Comm_SendText("ERR M_KYAW 0..0.5\r\n");
            return;
        }
        g_params.map_kyaw = v;
    } else if (strcmp(key, "M_OSCALE") == 0) {
        /* 打滑修正系数：实测"车跑一半、地图已到底"时把它调到 0.5 附近 */
        if (v < 0.3f || v > 2.0f) {
            Comm_SendText("ERR M_OSCALE 0.3..2.0\r\n");
            return;
        }
        g_params.map_oscale = v;
    } else if (strcmp(key, "M_TRACK") == 0) {
        if (v < 30.0f || v > 400.0f) {
            Comm_SendText("ERR M_TRACK 30..400\r\n");
            return;
        }
        g_params.map_track_mm = v;
    } else if (strcmp(key, "M_LD") == 0) {
        if (v < 20.0f || v > 600.0f) {
            Comm_SendText("ERR M_LD 20..600\r\n");
            return;
        }
        g_params.map_ld_mm = v;
    } else if (strcmp(key, "M_KFF") == 0) {
        if (v < 0.0f || v > 2.0f) {
            Comm_SendText("ERR M_KFF 0..2\r\n");
            return;
        }
        g_params.map_kff = v;
    } else if (strcmp(key, "M_KPOS") == 0) {
        if (v < 0.0f || v > 1.0f) {
            Comm_SendText("ERR M_KPOS 0..1\r\n");
            return;
        }
        g_params.map_kpos = v;
    } else if (strcmp(key, "M_KPD") == 0) {
        /* 光电 P 项的 D 增益。pos 换探头时会一帧跳 200，
         * 0.06 就给 12 counts —— 比整条差速限幅还大。 */
        if (v < 0.0f || v > 0.5f) {
            Comm_SendText("ERR M_KPD 0..0.5\r\n");
            return;
        }
        g_params.map_kpos_d = v;
    } else if (strcmp(key, "M_CPK") == 0) {
        /* 环岛相切点纠偏增益。0 = 关闭，弯道完全回到纯预建图开环。 */
        if (v < 0.0f || v > 0.5f) {
            Comm_SendText("ERR M_CPK 0..0.5\r\n");
            return;
        }
        g_params.map_cpk = v;
    } else if (strcmp(key, "M_CSPD") == 0) {
        /* 弯道限速系数：分区表判为弯道时速度乘它。
         * 0.55 × M_SPEED(6.0) = 3.3 counts/10ms ≈ 97mm/s。 */
        if (v < 0.30f || v > 1.0f) {
            Comm_SendText("ERR M_CSPD 0.3..1\r\n");
            return;
        }
        g_params.map_cspd = v;
    } else if (strcmp(key, "T_GYR") == 0) {
        /* 转向环里陀螺反馈的比例：0 = 只用编码器差速（老行为），1 = 只用陀螺。
         * 缓弯（R≈1200）只需要 8.3°/s，而编码器差速的分辨率是 8.6°/s ——
         * 缓弯要求的那点差速环路根本分辨不出来，必须靠陀螺。 */
        if (v < 0.0f || v > 1.0f) {
            Comm_SendText("ERR T_GYR 0..1\r\n");
            return;
        }
        g_params.turn_gyro = v;
    } else if (strcmp(key, "M_DIF") == 0) {
        /* 差速限幅比：目标速差 ≤ 平均速度 × 它。
         * 调大 = 急弯更有力（内轮反转更多），代价是刮擦/打滑更狠。 */
        if (v < 0.5f || v > 2.5f) {
            Comm_SendText("ERR M_DIF 0.5..2.5\r\n");
            return;
        }
        g_params.map_dif = v;
    } else if (strcmp(key, "M_KHD") == 0) {
        /* 混合模式航向项增益（counts/10ms 每 1°）。
         * 0 = 关闭，退回"只看光电"。太大直道会左右摆。
         * 2026-11-25 上限 1 → 3：丢掉线再找回线时 s_head 会被播一个
         * 车头-路径夹角的种子（封顶 40°），M_KHD×40 才是最狠的回正量，
         * 现场要能从 0.15 调到 0.3 试，原来的 1.0 上限本身够，
         * 但为了给 40° 种子留调节余量一并放宽到 3。 */
        if (v < 0.0f || v > 3.0f) {
            Comm_SendText("ERR M_KHD 0..3\r\n");
            return;
        }
        g_params.map_khd = v;
    } else if (strcmp(key, "M_SPEED") == 0) {
        if (v < 0.0f || v > 40.0f) {
            Comm_SendText("ERR M_SPEED 0..40\r\n");
            return;
        }
        g_params.map_speed = v;
    } else if (strcmp(key, "M_ALAT") == 0) {
        /* 横向加速度预算 mm/s^2：弯道限速 v = sqrt(a/κ)。
         * 调大 = 弯里更快；按 v²/R 估，R=200mm 想跑 200mm/s 要 200。 */
        if (v < 10.0f || v > 2000.0f) {
            Comm_SendText("ERR M_ALAT 10..2000 mm/s^2\r\n");
            return;
        }
        g_params.map_alat = v;
    } else if (strcmp(key, "M_SPEEDMIN") == 0) {
        if (v < 0.0f || v > 20.0f) {
            Comm_SendText("ERR M_SPEEDMIN 0..20\r\n");
            return;
        }
        g_params.map_speed_min = v;
    } else if (strcmp(key, "TSPEED") == 0) {
        /* 2026-11-24 起 TSPEED 不再参与控制：目标速度只来自循迹层
         * （s_line_speed），不循迹时恒为 0。保留这个 key 只为兼容旧脚本，
         * 但必须做范围检查 —— 原来是裸赋值，nan/inf 之外多大的数都能
         * 经 SAVE 写进 Flash，PARAM 回读时看着正常、实际早就没有意义。 */
        if (v < -60.0f || v > 60.0f) {
            Comm_SendText("ERR TSPEED -60..60 (unused)\r\n");
            return;
        }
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
        Comm_SendText("ERR key\r\n");
        return;
    }
    Comm_SendText("OK SET\r\n");
}

/* PID 可视化回执（上位机 tools/BluetoothConsole 的「调参」页曲线用）。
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

/* MOTOR= 台架测试：给某个轮子一个固定时长的占空比脉冲，到点自动停。
 * 只在电机停转时用于排查接线/方向，不能当正式功能用。 */
static uint8_t  s_motor_active;
static uint32_t s_motor_start;
static uint32_t s_motor_ms = MOTOR_TEST_MS;   /* 本次脉冲时长，MOTOR=x:v[:ms] 可指定 */

static void comm_command(const char *text)
{
    if (strcmp(text, "GET") == 0) {
        comm_report();          /* GET 与 STATUS 等价，只保留单行格式 */
    } else if (strcmp(text, "STATUS") == 0) {
        comm_report();
    } else if (strcmp(text, "PARAM") == 0) {
        /* 回读全部可调参数。格式与 SET 一致，可直接复制回下发。
         * 原来没有任何回读手段，调参前后无法对比，只能靠记。 */
        char msg[210];
        (void)snprintf(msg, sizeof(msg),
                       "PARAM A_KP=%.3f A_KI=%.3f A_KD=%.3f A_IMAX=%.1f A_OFFSET=%.2f "
                       "A_SOFT=%.1f FALL=%.1f\r\n",
                       (double)g_params.angle_kp, (double)g_params.angle_ki,
                       (double)g_params.angle_kd, (double)g_params.angle_integral_max,
                       (double)g_params.angle_out_offset, (double)g_params.angle_out_soft_zone,
                       (double)g_params.fall_angle_deg);
        Comm_SendText(msg);
        (void)snprintf(msg, sizeof(msg),
                       "PARAM S_KP=%.3f S_KI=%.4f S_KD=%.3f S_IMAX=%.1f S_MAX=%.1f POS_KP=%.3f POS_KD=%.3f "
                       "TURN=%.3f T_KI=%.3f T_KD=%.3f T_IMAX=%.1f T_MAX=%.1f TSPEED=%.1f T_GYR=%.2f\r\n",
                       (double)g_params.speed_kp, (double)g_params.speed_ki,
                       (double)g_params.speed_kd, (double)g_params.speed_integral_max,
                       (double)g_params.speed_out_max,
                       (double)g_params.pos_kp, (double)g_params.pos_kd,
                       (double)g_params.turn_kp,
                       (double)g_params.turn_ki, (double)g_params.turn_kd,
                       (double)g_params.turn_integral_max, (double)g_params.turn_out_max,
                       (double)g_params.target_speed, (double)g_params.turn_gyro);
        Comm_SendText(msg);
        (void)snprintf(msg, sizeof(msg),
                       "PARAM PZERO=%.2f PSIGN=%.0f PAXIS=%u GB=%.2f YB=%.2f "
                       "SRC=%u VER=%u\r\n",
                       (double)g_params.pitch_zero_deg, (double)g_params.pitch_sign,
                       (unsigned)g_params.pitch_axis,
                       (double)g_params.gyro_bias_dps, (double)g_params.yaw_bias_dps,
                       /* SRC：0 = 固件默认值，1 = Flash 记录。烧录后如果还是 1，
                        * 说明你看到的参数来自 Flash，不是新固件里的默认值。 */
                       (unsigned)Settings_GetSource(),
                       (unsigned)Settings_GetVersion());
        Comm_SendText(msg);
        (void)snprintf(msg, sizeof(msg),
                       "PARAM M_CPM=%.3f M_TRACK=%.1f M_LD=%.1f M_KFF=%.3f M_KYAW=%.3f "
                       "M_KPOS=%.3f M_KPD=%.3f M_KPOSE=%.3f M_SPEED=%.1f M_OSCALE=%.3f\r\n",
                       (double)g_params.map_cpm, (double)g_params.map_track_mm,
                       (double)g_params.map_ld_mm, (double)g_params.map_kff,
                       (double)g_params.map_kyaw, (double)g_params.map_kpos,
                       (double)g_params.map_kpos_d, (double)g_params.map_kpose,
                       (double)g_params.map_speed, (double)g_params.map_oscale);
        /* 2026-11-25 修：原来这一行没有被发送 —— 紧接着的下一次 snprintf
         * 在 Comm_SendText 之前就把 buf 覆盖成 M_ALAT 那一行了，
         * 所以日志里从来没见过 M_KFF / M_KPOS / M_SPEED 的实际值。 */
        Comm_SendText(msg);
        (void)snprintf(msg, sizeof(msg),
                       "PARAM M_ALAT=%.0f M_SPEEDMIN=%.2f M_KHD=%.3f M_DIF=%.2f M_CSPD=%.2f M_CPK=%.2f\r\n",
                       (double)g_params.map_alat, (double)g_params.map_speed_min,
                       (double)g_params.map_khd, (double)g_params.map_dif,
                       (double)g_params.map_cspd, (double)g_params.map_cpk);
        Comm_SendText(msg);
        (void)snprintf(msg, sizeof(msg),
                       "PARAM R_SPEED=%.1f R_RADIUS=%.0f R_COOL=%u "
                       "R_TMO=%u R_STRAIGHT=%u\r\n",
                       (double)g_params.ring_speed,
                       (double)g_params.ring_radius_mm,
                       (unsigned)g_params.ring_cool_ms,
                       (unsigned)g_params.ring_timeout_ms,
                       (unsigned)g_params.ring_straight_ms);
        Comm_SendText(msg);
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
        Line_Disable();
        Balance_SetLineMode(0U);
        Balance_Disable();
        Motor_Stop();
        Comm_SendText("OK DISABLE\r\n");
    } else if (strcmp(text, "ZERO") == 0) {
        if (Balance_IsEnabled() != 0U) {
            Comm_SendText("ERR DISABLE first\r\n");
        } else if (Attitude_Get()->valid == 0U) {
            Comm_SendText("ERR no IMU data\r\n");
        } else {
            char msg[80];
            Attitude_SetZeroFromNow();
            /* 把标定结果回显出来：以后"车看着水平但 P 显示 -6.5"时，
             * 一眼就能确认是零点问题而不是机械问题。 */
            (void)snprintf(msg, sizeof(msg), "OK ZERO PZERO=%.2f (P now reads 0)\r\n",
                           (double)g_params.pitch_zero_deg);
            Comm_SendText(msg);
        }
    } else if (strcmp(text, "CALGYRO") == 0) {
        /* 陀螺零偏自校准：车必须静止，约 1 秒后自动完成。 */
        if (Attitude_Get()->valid == 0U) {
            Comm_SendText("ERR no IMU data\r\n");
        } else if (Balance_IsEnabled() != 0U) {
            Comm_SendText("ERR DISABLE first\r\n");
        } else {
            Attitude_StartGyroCal();
            Comm_SendText("OK CALGYRO keep still 1s\r\n");
        }
    } else if (strcmp(text, "RECOVER") == 0) {
        if (Balance_IsEnabled() != 0U) {
            Comm_SendText("ERR DISABLE first\r\n");
        } else {
            Imu_RequestReinit();
            Comm_SendText("OK RECOVER\r\n");
        }
    } else if (strcmp(text, "SAVE") == 0) {
        /* 擦写一页会阻塞 30~50ms，平衡中绝对不允许。 */
        if (Balance_IsEnabled() != 0U || Line_IsRunning() != 0U) {
            Comm_SendText("ERR busy, DISABLE first\r\n");
        } else if (Settings_Save() != 0U) {
            Comm_SendText("OK SAVE\r\n");
        } else {
            Comm_SendText("ERR SAVE flash\r\n");
        }
    } else if (strcmp(text, "DEFAULTS") == 0) {
        /* 把固件里编译进去的默认参数写回 RAM 并落盘。
         * 用途：重新烧录后，Flash 里的旧记录会盖掉新的默认值 ——
         * 这就是"烧了新固件、参数还是老样子"。以前靠改 SETTINGS_VERSION
         * 硬作废，但那会把现场调好的其它参数一起清掉；现在可以按需恢复。 */
        if (Balance_IsEnabled() != 0U || Line_IsRunning() != 0U) {
            Comm_SendText("ERR busy, DISABLE and STOP first\r\n");
        } else if (Settings_LoadDefaults() != 0U) {
            Comm_SendText("OK DEFAULTS: firmware defaults loaded and saved\r\n");
        } else {
            Comm_SendText("ERR DEFAULTS flash write failed\r\n");
        }
    } else if (strcmp(text, "LINE P") == 0) {
        comm_line_params();
    } else if (strcmp(text, "MILEC") == 0) {
        Map_ResetOdometer();
        Comm_SendText("OK MILEC\r\n");
    } else if (strcmp(text, "MILE") == 0) {
        char msg[96];
        (void)snprintf(msg, sizeof(msg), "MILE CNT=%.0f MM=%.1f\r\n",
                       (double)Map_GetOdoCounts(), (double)Map_GetOdoMm());
        Comm_SendText(msg);
    } else if (strcmp(text, "TRACK 0") == 0 || strcmp(text, "TRACK 1") == 0) {
        /* 切换内置图：0 = 正式赛道，1 = 80x120 小矩形调试图 */
        if ((Map_IsRunning() != 0U) || (Line_IsRunning() != 0U)) {
            Comm_SendText("ERR busy, STOP first\r\n");
        } else {
            Map_SetTrack((uint8_t)(text[6] - '0'));
            if (text[6] == '0') {
                Comm_SendText("OK TRACK 0 official\r\n");
            } else {
                Comm_SendText("OK TRACK 1 small\r\n");
            }
        }
    } else if (strncmp(text, "MODE ", 5U) == 0) {
        /* 运行中不允许切换来源：车正在按某一路走，突然换一路会瞬间改变动作。 */
        if ((Map_IsRunning() != 0U) || (Line_IsRunning() != 0U)) {
            Comm_SendText("ERR busy, STOP first\r\n");
        } else if (strcmp(text, "MODE 0") == 0) {
            Map_SetMode(MAP_OFF);
            Line_Disable();
            Comm_SendText("OK MODE 0 sensor\r\n");
        } else if (strcmp(text, "MODE 1") == 0) {
            Line_Disable();
            Map_SetMode(MAP_OPEN);
            Comm_SendText("OK MODE 1 map open\r\n");
        } else if (strcmp(text, "MODE 2") == 0) {
            Line_Disable();
            Map_SetMode(MAP_HYBRID);
            Comm_SendText("OK MODE 2 map+photo\r\n");
        } else {
            Comm_SendText("ERR MODE 0|1|2\r\n");
        }
    } else if ((Map_IsRunning() != 0U) &&
               ((strcmp(text, "MAPC") == 0) ||
                (strncmp(text, "MAPP ", 5U) == 0) ||
                (strncmp(text, "MPOS ", 5U) == 0))) {
        /* 跑动中改路径或位姿会让前视点瞬间跳到别处，方向盘会突然打死。 */
        Comm_SendText("ERR busy, STOP first\r\n");
    } else if (strcmp(text, "MAPC") == 0) {
        Map_ClearPath();
        Comm_SendText("OK MAPC\r\n");
    } else if (strncmp(text, "MAPP ", 5U) == 0) {
        char *end = 0;
        long x = strtol(text + 5, &end, 10);
        long y = (end != 0) ? strtol(end, &end, 10) : 0;
        if (end == 0 || *end != '\0' || x < -30000 || x > 30000 ||
            y < -30000 || y > 30000) {
            Comm_SendText("ERR MAPP x y (mm)\r\n");
        } else if (Map_AddPoint((int16_t)x, (int16_t)y) == 0U) {
            Comm_SendText("ERR path full\r\n");
        } else {
            Comm_SendText("OK MAPP\r\n");
        }
    } else if (strncmp(text, "MPOS ", 5U) == 0) {
        /* MPOS x y h：位置 mm，h 单位 0.1°。环绕方向由车头朝向自动判定。 */
        char *end = 0;
        const char *hend;
        long x = strtol(text + 5, &end, 10);
        long y = (end != 0) ? strtol(end, &end, 10) : 0;
        float h = 0.0f;
        hend = (end != 0) ? parse_float(end, &h) : end;
        if ((end == 0) || (hend == end) || (*hend != '\0') ||
            x < -30000 || x > 30000 || y < -30000 || y > 30000 ||
            h < -100000.0f || h > 100000.0f) {
            Comm_SendText("ERR MPOS x y h(0.1deg)\r\n");
        } else {
            Map_SetPose((int16_t)x, (int16_t)y, h * 0.1f);
            Comm_SendText("OK MPOS\r\n");
        }
    } else if (strcmp(text, "MAP") == 0) {
        const MapStatus *m = Map_Get();
        char msg[360];
        (void)snprintf(msg, sizeof(msg),
                       "MAP TRK=%u MODE=%u RUN=%u SRV=%u BLK=%u RDY=%u N=%u WP=%u FIN=%u ZN=%u X=%.0f Y=%.0f "
                       "HD=%.1f H0=%.1f ODO=%.0f DS=%.0f K=%.5f KR=%.5f KP=%.5f ST=%.1f "
                       "STF=%.1f STP=%.1f POS=%.0f HDI=%.0f PC=%.1f SP=%.1f YB=%.2f "
                       "OSC=%.3f CAL=%.3f LS=%.0f LM=%.0f KIN=%u AR=%u AS=%u CPW=%u BL=%u CPF=%.1f "
                       "FS=%u ZB=%u SD=%d SW=%u PRA=%.0f\r\n",
                       (unsigned)Map_GetTrack(), (unsigned)m->mode, (unsigned)m->running,
                       (unsigned)m->rev, (unsigned)m->blocked,
                       (unsigned)m->ready, (unsigned)m->total,
                       (unsigned)m->wp, (unsigned)m->finished, (unsigned)m->zone,
                       (double)m->x_mm, (double)m->y_mm, (double)m->hd_deg, (double)m->hd0_deg,
                       (double)m->odo_mm, (double)m->tgt_d2, (double)m->kappa,
                       (double)m->kappa_raw, (double)m->kappa_path, (double)m->steer,
                       (double)m->steer_ff, (double)m->steer_pos,
                       (double)m->pos_meas, (double)m->head_int, (double)m->pose_corr,
                       (double)m->speed,
                       (double)g_params.yaw_bias_dps,
                       (double)m->oscale, (double)m->calib, (double)m->lost_mm,
                       (double)m->lm_fix,
                       (unsigned)m->lm_kind, (unsigned)m->lm_armed,
                       (unsigned)m->assist,
                       (unsigned)m->cp_win, (unsigned)m->blind_ms,
                       (double)m->cp_fix,
                       (unsigned)m->false_lost, (unsigned)m->zbits,
                       (int)m->search_dir, (unsigned)m->search_ms,
                       (double)m->pos_rate);
        Comm_SendText(msg);
    } else if (strncmp(text, "SPEEDTEST ", 10U) == 0) {
        /* SPEEDTEST <速度> <毫秒>：平衡状态下以给定速度直行一段时间，
         * 到点自动把目标速度归零。单位 counts/10ms（和 SP 同一套），
         * 参考 M_SPEED=6 ≈ 110mm/s。用来测"两个轮子跑不跑得直"。
         * 必须在 ENABLE 之后用 —— 没使能时这个目标根本不会被消费。 */
        const char *e = 0;
        float sp = 0.0f;
        long ms = 0;

        e = parse_float(text + 10U, &sp);
        if (e != 0) {
            ms = strtol(e, (char **)&e, 10);
        }
        if ((e == 0) || (*e != '\0') || (sp < -10.0f) || (sp > 10.0f) ||
            (ms < 100) || (ms > 20000)) {
            Comm_SendText("ERR TEST arg\r\n");
        } else if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE first\r\n");
        } else {
            Balance_StartSpeedTest(sp, (uint32_t)ms);
            Comm_SendText("OK TEST\r\n");
        }
    } else if (strncmp(text, "TURNTEST ", 9U) == 0) {
        /* TURNTEST <差速> <毫秒>：给转向环一个固定差速目标（counts/10ms），
         * 用来测"给多少偏置能把跑偏纠正回来"—— 也就是直线补偿量。
         * 正 = 左轮更快 = 车头右转。 */
        const char *e = 0;
        float b = 0.0f;
        long ms = 0;

        e = parse_float(text + 9U, &b);
        if (e != 0) {
            ms = strtol(e, (char **)&e, 10);
        }
        if ((e == 0) || (*e != '\0') || (b < -15.0f) || (b > 15.0f) ||
            (ms < 100) || (ms > 20000)) {
            Comm_SendText("ERR TEST arg\r\n");
        } else if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE first\r\n");
        } else {
            Balance_StartTurnTest(b, (uint32_t)ms);
            Comm_SendText("OK TEST\r\n");
        }
    } else if (strncmp(text, "PIVOT ", 6U) == 0) {
        /* PIVOT <角度>：原地转向测试，按车头航向转指定角度。
         * 正 = 右转（顺时针），负 = 左转。单位：度。 */
        const char *e = 0;
        float a = 0.0f;

        e = parse_float(text + 6U, &a);
        if ((e == 0) || (*e != '\0') || (a < -360.0f) || (a > 360.0f)) {
            Comm_SendText("ERR PIVOT arg\r\n");
        } else if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE first\r\n");
        } else {
            Balance_StartPivotTest(a);
            Comm_SendText("OK PIVOT\r\n");
        }
    } else if (strncmp(text, "MOTOR=", 6U) == 0) {
        const char *p = text + 6;
        int which = (*p == 'L') ? 0 : (*p == 'R') ? 1 : (*p == 'B') ? 2 : -1;
        uint8_t has_colon = (uint8_t)((p[0] != '\0') && (p[1] == ':'));
        char *end = 0;
        long v = (which >= 0 && has_colon != 0U) ? strtol(p + 2, &end, 10) : 0;
        long ms = (long)MOTOR_TEST_MS;
        if ((end != 0) && (*end == ':')) {
            /* 可选脉冲时长：台架上要看清轮子能否【持续】转，300ms 往往不够 */
            char *de = 0;
            long d = strtol(end + 1, &de, 10);
            if ((de != end + 1) && (*de == 0) && (d >= 50) && (d <= 10000)) {
                ms = d;
                end = de;
            }
        }
        if ((which < 0) || (has_colon == 0U) || (end == p + 2) || (*end != 0) ||
            (v < -100) || (v > 100)) {
            Comm_SendText("ERR MOTOR=L|R|B:duty[-100..100][:ms]\r\n");
        } else {
            Line_Disable();
            Balance_SetLineMode(0U);
            Balance_Disable();
            Motor_Set((which != 1) ? (int16_t)v : 0, (which != 0) ? (int16_t)v : 0);
            s_motor_active = 1U;
            s_motor_start = HAL_GetTick();
            s_motor_ms = (uint32_t)ms;
            Comm_SendText("OK MOTOR\r\n");
        }
    } else if (strncmp(text, "SET ", 4U) == 0) {
        comm_set(text + 4);
    } else if (strcmp(text, "START") == 0 || strcmp(text, "RUN") == 0) {
        /* 一条命令完成“使能平衡 + 软起步循迹”，适合比赛发车。 */
        if (Imu_GetStatus()->init_code < 0 || Imu_Get()->ready == 0U) {
            Comm_SendText("ERR IMU no data, send RECOVER\r\n");
        } else if (Map_IsRunning() != 0U || Line_IsRunning() != 0U) {
            Comm_SendText("ERR already running, STOP first\r\n");
        } else if ((fabsf(Attitude_Get()->pitch_deg) > 6.0f) ||
                   (fabsf(Imu_GyrToDps(Imu_Get()->gz)) > 40.0f)) {
            /* 发车那一刻车必须是【静止 + 基本直立】。
             *
             * 2026-11-24 21:12：按 START 那一帧 GZ=+47.7°/s、SL-SR=20，
             *   1.6 秒后 P=79° 倒地。
             * 2026-11-24 21:15：按 START 那一刻 pitch 静止地停在 8.07°，
             *   三帧纹丝不动 → D 项（-Kd×Δ俯仰）恒为 0，只剩很弱的 P，
             *   拉不回来，车往前跑越趴越低，最后 P=105° 倒地。
             *   同参数、12:17 那次第一次采样也是 8.02°，但下一帧就掉到
             *   2.31° —— 俯仰在快速变化，D 项 ≈ +51 一脚蹬回来，跑完了全程。
             *
             * 结论：静态歪着的 8° 是这个平衡环救不回来的（D 项不起作用），
             * 所以门槛必须收到 6°。20° 形同虚设。 */
            char msg[140];
            (void)snprintf(msg, sizeof(msg),
                           "ERR not steady P=%.1f GZ=%.1f; level? DISABLE then ZERO\r\n",
                           (double)Attitude_Get()->pitch_deg,
                           (double)Imu_GyrToDps(Imu_Get()->gz));
            Comm_SendText(msg);
        } else {
            g_params.target_speed = 0.0f;
            if (Map_GetMode() != MAP_OFF) {
                /* 地图模式：先确认真的能走，再开平衡。
                 * 以前无条件回 OK START，而 Map_Step 的方向一致性保护
                 * （BLK=1）会让地图一直输出 SP=0/STEER=0 —— 车原地不动，
                 * 日志里却是"已发车"，2026-11-24 实测就是这样被误导的。 */
                const MapStatus *m = Map_Get();
                uint8_t why = Map_RunStart();
                if (why != 0U) {
                    char msg[96];
                    if (why == 1U) {
                        Comm_SendText("ERR map no path: click the track first (RDY=1)\r\n");
                    } else if (why == 3U) {
                        Comm_SendText("ERR map finished: click a new start point (MPOS)\r\n");
                    } else {
                        (void)snprintf(msg, sizeof(msg),
                                       "ERR map heading %.0f vs %.0f deg, resend MPOS\r\n",
                                       (double)m->hd_deg, (double)m->hd0_deg);
                        Comm_SendText(msg);
                    }
                } else {
                    if (Balance_IsEnabled() == 0U) {
                        Balance_Enable();
                    }
                    Comm_SendText("OK START\r\n");
                }
            } else {
                if (Balance_IsEnabled() == 0U) {
                    Balance_Enable();
                }
                Line_Start(HAL_GetTick());
                Comm_SendText("OK START\r\n");
            }
        }
    } else if (strcmp(text, "STOP") == 0 || strcmp(text, "HALT") == 0) {
        /* 软停车：速度斜坡到 0，然后退出循迹；平衡环保持运行，
         * 所以车会原地直立，而不是 Motor_Stop 后倒下。 */
        g_params.target_speed = 0.0f;
        if (Map_IsRunning() != 0U) {
            Map_RunStop();
            Balance_SetLineMode(0U);
            Comm_SendText("OK STOP map, balance keeps running\r\n");
        } else if (Line_IsRunning() != 0U) {
            Line_Stop(HAL_GetTick());
            Comm_SendText("OK STOP: ramping down, balance keeps running\r\n");
        } else {
            Balance_SetLineMode(0U);
            Line_Disable();
            Comm_SendText("OK STOP balancing\r\n");
        }
    } else if (strcmp(text, "ESTOP") == 0) {
        /* 紧急停：立即断输出并退出平衡，车会倒，仅用于危险时刻。 */
        Line_Disable();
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
            Line_Disable();
            Comm_SendText("OK LINE OFF\r\n");
        }
    } else if (strcmp(text, "LINE RESET") == 0) {
        if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE balance first\r\n");
        } else {
            Line_Start(HAL_GetTick());   /* 复位滤波器与状态机，重新软起步 */
            Comm_SendText("OK LINE RESET\r\n");
        }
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
        Comm_SendText("HELP: GET STATUS PID SAVE E D START STOP ZERO SET LINE MODE "
                      "MAP MAPC MAPP MPOS MILE MOTOR SPEEDTEST TURNTEST PIVOT\r\n");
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

    if ((s_motor_active != 0U) &&
        ((uint32_t)(HAL_GetTick() - s_motor_start) >= s_motor_ms)) {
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
