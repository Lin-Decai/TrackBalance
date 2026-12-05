#include "comm.h"
#include "app_config.h"
#include "attitude.h"
#include "balance.h"
#include "encoder.h"
#include "imu_bmi320.h"
#include "line_track.h"
#include "map_track.h"
#include "segmented_track.h"
#include "motor.h"
#include "param.h"
#include "photoelectric.h"
#include "settings.h"
#include "telemetry_format.h"
#include "usart.h"
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define COMM_RX_CAPACITY 128U
#define COMM_LINE_CAPACITY 64U

/* MOTOR= 台架测试的脉冲时长。原 app_config.h 的 MOTOR_PULSE_MS 已随清理删除。 */
#define MOTOR_TEST_MS 300U
#define COMM_TX_CAPACITY 2048U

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
    char message[320];

    int len = Telemetry_Format(message, sizeof(message),
        "STATUS EN=%u WHY=%u RUN=%u STA=%u "
        "B=%02X LV=%02X EL=%u EF=%02X ES=%02X GP=%u LM=%u POS=%d SP=%.1f "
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
        (unsigned)l->element, (unsigned)l->element_first, (unsigned)l->element_seen,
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
    uint16_t    off : 10;
    uint16_t    type : 2;
    int16_t     lo;
    int16_t     hi;
} LpDef;

_Static_assert(sizeof(LineParams) <= 1024U && sizeof(Mode3Params) <= 1024U,
               "parameter offsets must fit in the compact table");
#define LP_SCALE(t) ((t) == LP_F32 ? 100.0f : 1.0f)
#define LP_DEF(t, f, lo, hi) \
    { (uint16_t)offsetof(LineParams, f), t, \
      (int16_t)((lo) * LP_SCALE(t)), (int16_t)((hi) * LP_SCALE(t)) }

#define LINE_PARAMS(P) \
    P(L_KP,         LP_F32, kp,                 0.0f,  2.0f) \
    P(L_KD,         LP_F32, kd,                 0.0f,  5.0f) \
    P(L_KDYAW,     LP_F32, kd_yaw,            -0.5f,  0.5f) \
    P(L_POSA,       LP_F32, pos_alpha,          0.05f, 1.0f) \
    P(L_DA,         LP_F32, d_alpha,            0.02f, 1.0f) \
    P(L_DEAD,       LP_I16, pos_dead,           0.0f,  100.0f) \
    P(L_STEERMAX,   LP_F32, steer_max,          1.0f,  30.0f) \
    P(L_RAMP,       LP_F32, steer_ramp,         0.0f,  50.0f) \
    P(L_BASE,       LP_F32, speed_base,         0.0f,  60.0f) \
    P(L_STRAIGHT,   LP_F32, speed_straight,     0.0f,  60.0f) \
    P(L_LOSTMS,     LP_U16, lost_ms,            10.0f, 2000.0f) \
    P(L_SEARCH,     LP_F32, search_steer,       0.0f,  30.0f) \
    P(L_SEARCHMS,   LP_U16, search_timeout_ms,  100.0f,10000.0f) \
    P(L_FLIPSHARP,  LP_F32, flip_sharp_deg,     20.0f,  300.0f) \
    P(L_FLIPGENTLE, LP_F32, flip_gentle_deg,    20.0f,  300.0f) \
    P(L_SHARPCANCEL,LP_U16, sharp_cancel_ms,     0.0f,  2000.0f) \
    P(L_STARTMS,    LP_U16, start_ramp_ms,      0.0f,  5000.0f) \
    P(L_STOPMS,    LP_U16, stop_ramp_ms,       0.0f,  5000.0f) \
    P(L_ETABLE, LP_U16, element_table, 0.0f, 1.0f) \
    P(L_EWIN, LP_U16, element_ms, 10.0f, 3000.0f) \
    P(L_ECNT, LP_U16, element_counts, 1.0f, 5000.0f) \
    P(L_EFAST, LP_U16, element_fast_ms, 10.0f, 1000.0f) \
    P(L_E90LOCK, LP_U16, element_corner_lock_ms, 0.0f, 5000.0f) \
    P(L_EHOLD, LP_U16, corner90.hold_ms, 10.0f, 1000.0f) \
    P(L_ESLOW, LP_F32, element_speed, 0.0f, 20.0f) \
    P(L_EANGLE, LP_F32, element_angle, 1.0f, 180.0f) \
    P(L_ESRCH, LP_U16, element_search_ms, 50.0f, 10000.0f) \
    P(L_ECROSS, LP_F32, element_cross, 0.0f, 15.0f) \
    P(L_EBRAKE, LP_U16, corner90.brake_ms, 50.0f, 5000.0f) \
    P(L_EBFWD, LP_U16, element_back_forward_max, 0.0f, 10.0f) \
    P(L_EBTURN, LP_U16, corner90.back_brake_ms, 0.0f, 5000.0f) \
    P(L_ESTOP, LP_F32, corner90.stop, 0.0f, 10.0f) \
    P(L_EBACK, LP_F32, corner90.back_speed, 0.1f, 20.0f) \
    P(L_EBSLOW, LP_U16, corner90.back_slow_counts, 0.0f, 5000.0f) \
    P(L_EBCREEP, LP_F32, corner90.back_creep, 0.1f, 20.0f) \
    P(L_EBMS, LP_U16, corner90.back_ms, 50.0f, 10000.0f) \
    P(L_EBCNT, LP_U16, corner90.back_counts, 1.0f, 5000.0f) \
    P(L_EBMAR, LP_U16, element_back_margin, 0.0f, 1000.0f) \
    P(L_EHKP, LP_F32, corner90.heading_kp, 0.0f, 3.0f) \
    P(L_EHMAX, LP_F32, corner90.heading_max, 0.0f, 20.0f) \
    P(L_ETURN, LP_F32, corner90.turn_speed, 0.1f, 20.0f) \
    P(L_EINNER, LP_F32, corner90.inner, 0.0f, 15.0f) \
    P(L_EPWM, LP_F32, corner90.turn_duty, 1.0f, 200.0f) \
    P(L_EPKP, LP_F32, corner90.pivot_kp, 0.01f, 3.0f) \
    P(L_EPDEAD, LP_F32, corner90.pivot_dead, 0.0f, 30.0f) \
    P(L_EPEXTRA, LP_F32, corner90.pivot_extra, 0.0f, 90.0f) \
    P(L_ET90, LP_F32, element_turn90, 0.0f, 180.0f) \
    P(L_E90MIN, LP_U16, element_turn90_min, 0.0f, 180.0f) \
    P(L_ET120, LP_F32, element_turn120, 1.0f, 180.0f) \
    P(L_ETMS, LP_U16, corner90.turn_ms, 100.0f, 12000.0f) \
    P(L_ERDEG, LP_U16, element_ring_deg, 30.0f, 720.0f) \
    P(L_ERENTRY, LP_F32, element_ring_entry, 0.0f, 180.0f) \
    P(L_ERSPEED, LP_F32, element_ring_speed, 0.1f, 20.0f) \
    P(L_E90MAX, LP_F32, corner90.steer_max, 1.0f, 30.0f) \
    P(L_E90RAMP, LP_F32, corner90.steer_ramp, 0.0f, 50.0f) \
    P(L_EREASE, LP_F32, corner90.ramp, 0.0f, 20.0f) \
    P(L_12BRK, LP_U16, corner120.brake_ms, 50.0f, 5000.0f) \
    P(L_12STOP, LP_F32, corner120.stop, 0.0f, 10.0f) \
    P(L_12BACK, LP_F32, corner120.back_speed, 0.1f, 20.0f) \
    P(L_12BANGLE, LP_F32, corner120_back_angle, 1.0f, 180.0f) \
    P(L_12BINNER, LP_F32, corner120_back_inner, 0.0f, 15.0f) \
    P(L_12BPWM, LP_F32, corner120_back_duty, 1.0f, 200.0f) \
    P(L_12CREEP, LP_F32, corner120.back_creep, 0.1f, 20.0f) \
    P(L_12SLOW, LP_U16, corner120.back_slow_counts, 0.0f, 5000.0f) \
    P(L_12BMS, LP_U16, corner120.back_ms, 50.0f, 10000.0f) \
    P(L_12BCNT, LP_U16, corner120.back_counts, 1.0f, 5000.0f) \
    P(L_12SSPD, LP_F32, corner120_straight_back_speed, 0.1f, 20.0f) \
    P(L_12SCNT, LP_U16, corner120_straight_back_counts, 0.0f, 5000.0f) \
    P(L_12SMS, LP_U16, corner120_straight_back_ms, 50.0f, 10000.0f) \
    P(L_12HKP, LP_F32, corner120.heading_kp, 0.0f, 3.0f) \
    P(L_12HMAX, LP_F32, corner120.heading_max, 0.0f, 20.0f) \
    P(L_12BT, LP_U16, corner120.back_brake_ms, 0.0f, 5000.0f) \
    P(L_12TMIN, LP_F32, corner120_center_min_angle, 0.0f, 180.0f) \
    P(L_12FSPD, LP_F32, corner120_forward_speed, 0.05f, 20.0f) \
    P(L_12FDIFF, LP_F32, corner120_forward_steer, 0.0f, 30.0f) \
    P(L_12TURN, LP_F32, corner120.turn_speed, 0.1f, 20.0f) \
    P(L_12INNER, LP_F32, corner120.inner, 0.0f, 15.0f) \
    P(L_12PWM, LP_F32, corner120.turn_duty, 1.0f, 200.0f) \
    P(L_12PKP, LP_F32, corner120.pivot_kp, 0.01f, 3.0f) \
    P(L_12PDEAD, LP_F32, corner120.pivot_dead, 0.0f, 30.0f) \
    P(L_12EXTRA, LP_F32, corner120.pivot_extra, 0.0f, 90.0f) \
    P(L_12TMS, LP_U16, corner120.turn_ms, 100.0f, 12000.0f) \
    P(L_12MAX, LP_F32, corner120.steer_max, 1.0f, 30.0f) \
    P(L_12RAMP, LP_F32, corner120.steer_ramp, 0.0f, 50.0f) \
    P(L_12EASE, LP_F32, corner120.ramp, 0.0f, 20.0f) \
    P(L_12HOLD, LP_U16, corner120.hold_ms, 10.0f, 1000.0f) \
    P(L_EOMS, LP_U16, element_offset_ms, 10.0f, 3000.0f) \
    P(L_EOCNT, LP_U16, element_offset_counts, 1.0f, 5000.0f) \
    P(L_EXWIN, LP_U16, element_cross_ms, 10.0f, 3000.0f) \
    P(L_EXCNT, LP_U16, element_cross_counts, 1.0f, 5000.0f) \
    P(L_EXHOLD, LP_U16, element_cross_hold_ms, 10.0f, 1000.0f) \
    P(L_EXSLOW, LP_F32, element_cross_speed, 0.0f, 20.0f) \
    P(L_EXSPD, LP_F32, element_cross_straight, 0.0f, 60.0f) \
    P(L_ESPD, LP_F32, element_search_speed, 0.0f, 20.0f) \
    P(L_ESDIFF, LP_F32, element_search_steer, 0.0f, 30.0f) \
    P(L_ESPWM, LP_F32, element_search_turn_duty, 1.0f, 100.0f) \
    P(L_ELSPD, LP_F32, element_lost_speed, 0.0f, 20.0f) \
    P(L_ERWIN, LP_U16, element_ring_ms, 10.0f, 3000.0f) \
    P(L_ERCNT, LP_U16, element_ring_counts, 1.0f, 5000.0f) \
    P(L_ERHOLD, LP_U16, element_ring_hold_ms, 10.0f, 1000.0f) \
    P(L_ERSLOW, LP_F32, element_ring_slow, 0.0f, 20.0f) \
    P(L_EREXIT, LP_F32, element_ring_exit_speed, 0.0f, 60.0f) \
    P(L_ERMAX, LP_F32, element_ring_steer_max, 1.0f, 30.0f) \
    P(L_ERRAMP, LP_F32, element_ring_steer_ramp, 0.0f, 50.0f) \
    P(L_EOHOLD, LP_U16, element_offset_hold_ms, 10.0f, 1000.0f) \
    P(L_EXEASE, LP_F32, element_cross_ramp, 0.0f, 20.0f) \
    P(L_EXRAMP, LP_F32, element_cross_steer_ramp, 0.0f, 50.0f) \
    P(L_EREASE_R, LP_F32, element_ring_ramp, 0.0f, 20.0f)

static const LpDef kLpDefs[] = {
#define P(name, type, field, lo, hi) LP_DEF(type, field, lo, hi),
    LINE_PARAMS(P)
#undef P
};
static const char kLpNames[] =
#define P(name, type, field, lo, hi) #name "\0"
    LINE_PARAMS(P)
#undef P
    ;

#define LP_COUNT (sizeof(kLpDefs) / sizeof(kLpDefs[0]))

/* A mode 3 descriptor contains the float offset and its value domain. */
enum { M3_SIGNED, M3_MAG, M3_POS, M3_MS, M3_PWM };
#define M3_DEF_SHIFT 3U
#define M3_MAX_MS 16777215.0f
static const uint16_t kMode3Defs[] = {
#define R(name, value, kind)
#define P(name, value, kind) (uint16_t)((offsetof(Mode3Params, name) << M3_DEF_SHIFT) | (kind)),
    MODE3_PARAMS(P, R)
#undef P
};
static const char kMode3Names[] =
#define P(name, value, kind) #name "\0"
    MODE3_PARAMS(P, R)
#undef P
#undef R
    ;
#define MODE3_COUNT (sizeof(kMode3Defs) / sizeof(kMode3Defs[0]))

static float lp_get(const LpDef *d, const uint8_t *base)
{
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
static void comm_track_params(const LpDef *defs, uint32_t count, const char *name,
                              const uint8_t *base, const char *prefix)
{
    char buf[150];
    uint32_t len = 3U;
    memcpy(buf, prefix, len);
    char item[40];

    for (uint32_t i = 0U; i < count; ++i, name += strlen(name) + 1U) {
        float value;
        if (defs) value = lp_get(&defs[i], base);
        else memcpy(&value, base + (kMode3Defs[i] >> M3_DEF_SHIFT), sizeof(value));
        (void)Telemetry_Format(item, sizeof(item), defs ? "%s=%.4g " : "%s=%.9g ",
                               name, (double)value);
        uint32_t item_len = (uint32_t)strlen(item);
        if (len + item_len >= (sizeof(buf) - 1U)) {
            buf[len] = '\0';
            Comm_SendText(buf);
            Comm_SendText("\r\n");
            len = 3U;
            memcpy(buf, prefix, len);
        }
        memcpy(buf + len, item, item_len);
        len += item_len;
    }
    if (len > 3U) {
        buf[len] = '\0';
        Comm_SendText(buf);
        Comm_SendText("\r\n");
    }
}


static uint8_t lp_set(const LpDef *d, float v, uint8_t *base)
{
    float scale = LP_SCALE(d->type);
    if (!(v >= (float)d->lo / scale && v <= (float)d->hi / scale)) {
        return 0U;
    }
    if (d->type != LP_F32 && v != (float)(int32_t)v) {
        return 0U;
    }
    switch (d->type) {
    case LP_F32: memcpy(base + d->off, &v, sizeof(v)); break;
    case LP_U16: *(uint16_t *)(base + d->off) = (uint16_t)v; break;
    case LP_I16: *(int16_t *)(base + d->off) = (int16_t)v; break;
    default: return 0U;
    }
    return 1U;
}

/* 返回 1 表示这个 key 属于循迹参数（成功或越界都已回复）；0 表示不是。 */
/* Parameters with the same ranged-float encoding as the line tables. */
#define APP_TUNING_PARAMS(P) \
    P(S_MAX, speed_out_max, 1.0f, 30.0f) \
    P(T_MAX, turn_out_max, 1.0f, 100.0f) \
    P(M_CPM, map_cpm, 0.5f, 200.0f) \
    P(M_KPOSE, map_kpose, 0.0f, 2.0f) \
    P(M_KYAW, map_kyaw, 0.0f, 0.5f) \
    P(M_OSCALE, map_oscale, 0.3f, 2.0f) \
    P(M_KFF, map_kff, 0.0f, 2.0f) \
    P(M_KPOS, map_kpos, 0.0f, 1.0f) \
    P(M_KPD, map_kpos_d, 0.0f, 0.5f) \
    P(M_CPK, map_cpk, 0.0f, 0.5f) \
    P(M_CSPD, map_cspd, 0.30f, 1.0f) \
    P(T_GYR, turn_gyro, 0.0f, 1.0f) \
    P(M_DIF, map_dif, 0.5f, 2.5f) \
    P(M_KHD, map_khd, 0.0f, 3.0f) \
    P(M_SPEED, map_speed, 0.0f, 40.0f) \
    P(M_SPEEDMIN, map_speed_min, 0.0f, 20.0f) \
    P(TSPEED, target_speed, -60.0f, 60.0f) \
    P(FALL, fall_angle_deg, 10.0f, 180.0f)

static const LpDef kAppDefs[] = {
#define P(name, field, lo, hi) { (uint16_t)offsetof(AppParams, field), LP_F32, (int16_t)((lo) * 100), (int16_t)((hi) * 100) },
    APP_TUNING_PARAMS(P)
#undef P
};
static const char kAppNames[] =
#define P(name, field, lo, hi) #name "\0"
    APP_TUNING_PARAMS(P)
#undef P
    ;

static __attribute__((noinline)) uint32_t param_key_index(const char *key, const char *name,
                                                         uint32_t count)
{
    for (uint32_t i = 0; i < count; ++i, name += strlen(name) + 1U) {
        if (strcmp(key, name) == 0) return i;
    }
    return count;
}

static uint8_t mode3_value_valid(uint16_t kind, float v)
{
    if (!isfinite(v)) return 0U;
    if (kind == M3_SIGNED) return 1U;
    if (v < 0.0f) return 0U;
    if (kind == M3_POS) return v > 0.0f;
    if (kind == M3_PWM) return v <= 100.0f;
    if (kind == M3_MS) return v <= M3_MAX_MS && v == (float)(uint32_t)v;
    return 1U;
}

static uint8_t comm_mode3_set(const char *key, float v)
{
    uint32_t index = param_key_index(key, kMode3Names, MODE3_COUNT);
    if (index == MODE3_COUNT) return 0U;
    uint16_t def = kMode3Defs[index];
    if (Map_GetMode() == MAP_SEGMENTED && Map_IsRunning()) {
        Comm_SendText("ERR STOP first\r\n");
    } else if (!mode3_value_valid(def & ((1U << M3_DEF_SHIFT) - 1U), v)) {
        Comm_SendText("ERR value range\r\n");
    } else {
        memcpy((uint8_t *)&g_mode3 + (def >> M3_DEF_SHIFT), &v, sizeof(v));
        Comm_SendText("OK SET\r\n");
    }
    return 1U;
}

static uint8_t comm_track_set(const char *key, float v)
{
    if (key[1] == '3') return comm_mode3_set(key, v);
    uint8_t line = key[0] == 'L' && key[1] == '_';
    const char *name = line ? kLpNames : kAppNames;
    const LpDef *d = line ? kLpDefs : kAppDefs;
    uint32_t count = line ? LP_COUNT : sizeof(kAppDefs) / sizeof(kAppDefs[0]);
    uint32_t index = param_key_index(key, name, count);
    if (index == count) return 0U;
    d += index;
    uint8_t locked = line && d->off == offsetof(LineParams, element_table) && Line_IsEnabled();
    if (locked) {
        Comm_SendText("ERR STOP first\r\n");
    } else if (!lp_set(d, v, line ? (uint8_t *)Line_GetParams() : (uint8_t *)&g_params)) {
        char msg[64];
        float scale = LP_SCALE(d->type);
        (void)Telemetry_Format(msg, sizeof(msg), "ERR %s range %.3g..%.3g\r\n",
                               key, (double)((float)d->lo / scale),
                               (double)((float)d->hi / scale));
        Comm_SendText(msg);
    } else {
        Comm_SendText("OK SET\r\n");
    }
    return 1U;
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

/* Serial integer fields only accept decimal values in the command ranges. */
static long parse_integer(const char *text, const char **end)
{
    const char *p = text;
    while (*p == ' ' || *p == '\t') ++p;
    int negative = (*p == '-');
    if (*p == '+' || negative) ++p;
    const char *digits = p;
    long value = 0;
    while (*p >= '0' && *p <= '9') {
        if (value < 100000L) value = 10L * value + (*p - '0');
        ++p;
    }
    *end = (p != digits) ? p : text;
    return negative ? -value : value;
}

/* SET keys that directly assign a float after the common range checks. */
#define DIRECT_FLOAT_PARAMS(P) \
    P(A_KP, angle_kp) \
    P(A_KI, angle_ki) \
    P(A_KD, angle_kd) \
    P(A_OFFSET, angle_out_offset) \
    P(A_SOFT, angle_out_soft_zone) \
    P(A_IMAX, angle_integral_max) \
    P(S_KP, speed_kp) \
    P(S_KI, speed_ki) \
    P(S_KD, speed_kd) \
    P(S_IMAX, speed_integral_max) \
    P(POS_KP, pos_kp) \
    P(POS_KD, pos_kd) \
    P(TURN, turn_kp) \
    P(T_IMAX, turn_integral_max) \
    P(T_KI, turn_ki) \
    P(T_KD, turn_kd) \
    P(R_SPEED, ring_speed) \
    P(PZERO, pitch_zero_deg)

static uint8_t comm_set_direct_float(const char *key, float value)
{
    static const char names[] =
#define P(name, field) #name "\0"
        DIRECT_FLOAT_PARAMS(P)
#undef P
        ;
    _Static_assert(sizeof(AppParams) <= 256U, "direct SET offset must fit in a byte");
    static const uint8_t offsets[] = {
#define P(name, field) (uint8_t)offsetof(AppParams, field),
        DIRECT_FLOAT_PARAMS(P)
#undef P
    };
    uint32_t index = param_key_index(key, names, sizeof(offsets));
    if (index == sizeof(offsets)) return 0U;
    memcpy((uint8_t *)&g_params + offsets[index], &value, sizeof(value));
    return 1U;
}
#undef DIRECT_FLOAT_PARAMS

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

    if (comm_set_direct_float(key, v) != 0U) {
        Comm_SendText("OK SET\r\n");
        return;
    }
    if (strcmp(key, "R_STRAIGHT") == 0) {
        if (v < 0.0f || v > 10000.0f) {
            Comm_SendText("ERR R_STRAIGHT 0..10000\r\n");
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
            Comm_SendText("ERR R_COOL 0..120000\r\n");
            return;
        }
        g_params.ring_cool_ms = (uint32_t)v;
    } else if (strcmp(key, "R_TMO") == 0) {
        if (v < 2000.0f || v > 60000.0f) {
            Comm_SendText("ERR R_TMO 2000..60000\r\n");
            return;
        }
        g_params.ring_timeout_ms = (uint32_t)v;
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
    } else if (strcmp(key, "M_ALAT") == 0) {
        /* 横向加速度预算 mm/s^2：弯道限速 v = sqrt(a/κ)。
         * 调大 = 弯里更快；按 v²/R 估，R=200mm 想跑 200mm/s 要 200。 */
        if (v < 10.0f || v > 2000.0f) {
            Comm_SendText("ERR M_ALAT 10..2000\r\n");
            return;
        }
        g_params.map_alat = v;
    } else if (strcmp(key, "PSIGN") == 0) {
        g_params.pitch_sign = (v < 0.0f) ? -1.0f : 1.0f;
    } else if (strcmp(key, "PAXIS") == 0) {
        g_params.pitch_axis = (v != 0.0f) ? 1U : 0U;
    } else if (comm_track_set(key, v) != 0U) {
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
    int len = Telemetry_Format(message, sizeof(message),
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
    } else if (strcmp(text, "ENC") == 0) {
        const EncoderState *enc = Encoder_Get();
        char msg[40];
        (void)Telemetry_Format(msg, sizeof(msg), "ENC L=%ld R=%ld\r\n",
                       (long)enc->count_l, (long)enc->count_r);
        Comm_SendText(msg);
    } else if (strcmp(text, "STATUS") == 0) {
        comm_report();
    } else if (strcmp(text, "PARAM") == 0) {
        /* 回读全部可调参数。格式与 SET 一致，可直接复制回下发。
         * 原来没有任何回读手段，调参前后无法对比，只能靠记。 */
        char msg[210];
        (void)Telemetry_Format(msg, sizeof(msg),
                       "PARAM A_KP=%.3f A_KI=%.3f A_KD=%.3f A_IMAX=%.1f A_OFFSET=%.2f "
                       "A_SOFT=%.1f FALL=%.1f\r\n",
                       (double)g_params.angle_kp, (double)g_params.angle_ki,
                       (double)g_params.angle_kd, (double)g_params.angle_integral_max,
                       (double)g_params.angle_out_offset, (double)g_params.angle_out_soft_zone,
                       (double)g_params.fall_angle_deg);
        Comm_SendText(msg);
        (void)Telemetry_Format(msg, sizeof(msg),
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
        (void)Telemetry_Format(msg, sizeof(msg),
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
        (void)Telemetry_Format(msg, sizeof(msg),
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
        (void)Telemetry_Format(msg, sizeof(msg),
                       "PARAM M_ALAT=%.0f M_SPEEDMIN=%.2f M_KHD=%.3f M_DIF=%.2f M_CSPD=%.2f M_CPK=%.2f\r\n",
                       (double)g_params.map_alat, (double)g_params.map_speed_min,
                       (double)g_params.map_khd, (double)g_params.map_dif,
                       (double)g_params.map_cspd, (double)g_params.map_cpk);
        Comm_SendText(msg);
        (void)Telemetry_Format(msg, sizeof(msg),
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
            Comm_SendText("ERR IMU: RECOVER\r\n");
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
            Comm_SendText("ERR IMU: RECOVER\r\n");
        } else {
            char msg[80];
            Attitude_SetZeroFromNow();
            /* 把标定结果回显出来：以后"车看着水平但 P 显示 -6.5"时，
             * 一眼就能确认是零点问题而不是机械问题。 */
            (void)Telemetry_Format(msg, sizeof(msg), "OK ZERO PZERO=%.2f\r\n",
                           (double)g_params.pitch_zero_deg);
            Comm_SendText(msg);
        }
    } else if (strcmp(text, "CALGYRO") == 0) {
        /* 陀螺零偏自校准：车必须静止，约 1 秒后自动完成。 */
        if (Attitude_Get()->valid == 0U) {
            Comm_SendText("ERR IMU: RECOVER\r\n");
        } else if (Balance_IsEnabled() != 0U) {
            Comm_SendText("ERR DISABLE first\r\n");
        } else {
            Attitude_StartGyroCal();
            Comm_SendText("OK CALGYRO still 1s\r\n");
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
            Comm_SendText("ERR DISABLE first\r\n");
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
            Comm_SendText("ERR STOP/DISABLE\r\n");
        } else if (Settings_LoadDefaults() != 0U) {
            Comm_SendText("OK DEFAULTS: saved\r\n");
        } else {
            Comm_SendText("ERR DEFAULTS flash\r\n");
        }
    } else if (strcmp(text, "LINE P") == 0) {
        comm_track_params(kLpDefs, LP_COUNT, kLpNames, (const uint8_t *)Line_GetParams(), "LP ");
    } else if (strcmp(text, "MODE3 P") == 0) {
        comm_track_params(NULL, MODE3_COUNT, kMode3Names, (const uint8_t *)&g_mode3, "M3 ");
    } else if (strcmp(text, "MODE3") == 0) {
        const Mode3Status *o = Mode3_Get();
        char msg[208];
        Telemetry_Format(msg, sizeof(msg),
                         "MODE3 PH=%u SEG=%u C=%u DIR=%d ANG=%.1f REM=%.0f LAT=%.0f HDERR=%.0f STABLE=%u WHY=%u WS=%.2f WK=%.0f PG=%.1f CE=%u CB=%08lX CT=%lu\r\n",
                         (unsigned)o->phase, (unsigned)o->segment, (unsigned)o->corner, (int)o->side,
                         (double)o->turn, (double)o->to_handoff, (double)o->lateral, (double)o->heading_error,
                         (unsigned)o->stable_ms, (unsigned)o->reason,
                         (double)o->wheel_mean,
                         (double)o->wheel_peak, (double)o->pitch_rate, (unsigned)o->candidate_exit,
                         (unsigned long)o->candidate_bits, (unsigned long)o->candidate_ms);
        Comm_SendText(msg);
    } else if (strcmp(text, "MILEC") == 0) {
        Map_ResetOdometer();
        Comm_SendText("OK MILEC\r\n");
    } else if (strcmp(text, "MILE") == 0) {
        char msg[96];
        (void)Telemetry_Format(msg, sizeof(msg), "MILE CNT=%.0f MM=%.1f\r\n",
                       (double)Map_GetOdoCounts(), (double)Map_GetOdoMm());
        Comm_SendText(msg);
    } else if (strcmp(text, "TRACK 0") == 0 || strcmp(text, "TRACK 1") == 0) {
        /* 切换内置图：0 = 正式赛道，1 = 80x120 小矩形调试图 */
        if ((Map_IsRunning() != 0U) || (Line_IsRunning() != 0U)) {
            Comm_SendText("ERR STOP first\r\n");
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
            Comm_SendText("ERR STOP first\r\n");
        } else {
            static const char *const replies[] = {
                "OK MODE 0 sensor\r\n",
                "OK MODE 1 map open\r\n",
                "OK MODE 2 map+photo\r\n",
                "OK MODE 3 segmented\r\n",
            };
            uint8_t mode = (uint8_t)(text[5] - '0');
            if (mode > MAP_SEGMENTED || text[6] != '\0') {
                Comm_SendText("ERR MODE 0|1|2|3\r\n");
            } else {
                if (mode == MAP_OFF) Map_SetMode(MAP_OFF);
                Line_Disable();
                if (mode == MAP_SEGMENTED) Map_SetTrack(0U);
                if (mode != MAP_OFF) Map_SetMode((MapMode)mode);
                Comm_SendText(replies[mode]);
            }
        }
    } else if ((Map_IsRunning() != 0U) &&
               ((strcmp(text, "MAPC") == 0) ||
                (strncmp(text, "MAPP ", 5U) == 0) ||
                (strncmp(text, "MPOS ", 5U) == 0))) {
        /* 跑动中改路径或位姿会让前视点瞬间跳到别处，方向盘会突然打死。 */
        Comm_SendText("ERR STOP first\r\n");
    } else if (strcmp(text, "MAPC") == 0) {
        Map_ClearPath();
        Comm_SendText("OK MAPC\r\n");
    } else if (strncmp(text, "MAPP ", 5U) == 0) {
        const char *end;
        long x = parse_integer(text + 5, &end);
        const char *y_start = end;
        long y = parse_integer(y_start, &end);
        if (y_start == text + 5 || end == y_start || *end != '\0' || x < -30000 || x > 30000 ||
            y < -30000 || y > 30000) {
            Comm_SendText("ERR MAPP x y (mm)\r\n");
        } else if (Map_AddPoint((int16_t)x, (int16_t)y) == 0U) {
            Comm_SendText("ERR path full\r\n");
        } else {
            Comm_SendText("OK MAPP\r\n");
        }
    } else if (strncmp(text, "MPOS ", 5U) == 0) {
        /* MPOS x y h：位置 mm，h 单位 0.1°。环绕方向由车头朝向自动判定。 */
        const char *end;
        long x = parse_integer(text + 5, &end);
        const char *y_start = end;
        long y = parse_integer(y_start, &end);
        float h = 0.0f;
        const char *hend = parse_float(end, &h);
        if (y_start == text + 5 || end == y_start || (hend == end) || (*hend != '\0') ||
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
        (void)Telemetry_Format(msg, sizeof(msg),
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
    } else if (strncmp(text, "SPEEDTEST ", 10U) == 0 ||
               strncmp(text, "TURNTEST ", 9U) == 0 || strncmp(text, "PIVOT ", 6U) == 0) {
        /* Timed tests use counts/10ms. PIVOT uses signed chassis degrees. */
        uint8_t pivot = text[0] == 'P';
        uint8_t speed = text[0] == 'S';
        float target = 0.0f;
        long ms = 0;
        const char *e = parse_float(text + (pivot ? 6U : speed ? 10U : 9U), &target);
        if (!pivot) {
            ms = parse_integer(e, &e);
        }
        float max_target = pivot ? 180.0f : speed ? 10.0f : 15.0f;
        if (*e || fabsf(target) > max_target ||
            (pivot ? target == 0.0f : ms < 100 || ms > 20000)) {
            Comm_SendText("ERR TEST arg\r\n");
        } else if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE first\r\n");
        } else if (pivot && (Map_IsRunning() || Line_IsRunning())) {
            Comm_SendText("ERR STOP first\r\n");
        } else if (pivot && !Attitude_Get()->valid) {
            Comm_SendText("ERR IMU: RECOVER\r\n");
        } else {
            if (speed) Balance_StartSpeedTest(target, (uint32_t)ms);
            else Balance_StartTurnTest(target, pivot ? (uint32_t)g_mode3.O390_TMO : (uint32_t)ms,
                                       pivot ? g_mode3.O390_PWM : 0.0f);
            Comm_SendText("OK TEST\r\n");
        }
    } else if (strncmp(text, "MOTOR=", 6U) == 0) {
        const char *p = text + 6;
        int which = (*p == 'L') ? 0 : (*p == 'R') ? 1 : (*p == 'B') ? 2 : -1;
        uint8_t has_colon = (uint8_t)((p[0] != '\0') && (p[1] == ':'));
        const char *end = 0;
        long v = (which >= 0 && has_colon != 0U) ? parse_integer(p + 2, &end) : 0;
        long ms = (long)MOTOR_TEST_MS;
        if ((end != 0) && (*end == ':')) {
            /* 可选脉冲时长：台架上要看清轮子能否【持续】转，300ms 往往不够 */
            const char *de;
            long d = parse_integer(end + 1, &de);
            if ((de != end + 1) && (*de == 0) && (d >= 50) && (d <= 10000)) {
                ms = d;
                end = de;
            }
        }
        if ((which < 0) || (has_colon == 0U) || (end == p + 2) || (*end != 0) ||
            (v < -100) || (v > 100)) {
            Comm_SendText("ERR MOTOR=L|R|B:-100..100[:ms]\r\n");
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
            Comm_SendText("ERR IMU: RECOVER\r\n");
        } else if (Map_IsRunning() != 0U || Line_IsRunning() != 0U) {
            Comm_SendText("ERR STOP first\r\n");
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
            (void)Telemetry_Format(msg, sizeof(msg),
                           "ERR not steady P=%.1f GZ=%.1f\r\n",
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
                        Comm_SendText("ERR map needs MPOS\r\n");
                    } else if (why == 4U) {
                        Comm_SendText("ERR MODE3 TRACK 0\r\n");
                    } else if (why == 3U) {
                        Comm_SendText("ERR lap done, MPOS\r\n");
                    } else {
                        (void)Telemetry_Format(msg, sizeof(msg),
                                       "ERR HD %.0f/%.0f deg, MPOS\r\n",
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
        Balance_CancelPivotTest();
        /* 软停车：速度斜坡到 0，然后退出循迹；平衡环保持运行，
         * 所以车会原地直立，而不是 Motor_Stop 后倒下。 */
        g_params.target_speed = 0.0f;
        if (Map_IsRunning() != 0U) {
            Map_RunStop();
            Balance_SetLineMode(0U);
        } else if (Line_IsRunning() != 0U) {
            Line_Stop(HAL_GetTick());
        } else {
            Balance_SetLineMode(0U);
            Line_Disable();
        }
        Comm_SendText("OK STOP\r\n");
    } else if (strcmp(text, "ESTOP") == 0) {
        /* 紧急停：立即断输出并退出平衡，车会倒，仅用于危险时刻。 */
        Line_Disable();
        Balance_SetLineMode(0U);
        Balance_Disable();
        Motor_Stop();
        Comm_SendText("OK ESTOP motors off\r\n");
    } else if (strcmp(text, "LINE ON") == 0) {
        if (Map_GetMode() == MAP_SEGMENTED) {
            Comm_SendText("ERR use START in MODE3\r\n");
        } else if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE first\r\n");
        } else {
            g_params.target_speed = 0.0f;
            Line_Start(HAL_GetTick());
            Comm_SendText("OK LINE ON\r\n");
        }
    } else if (strcmp(text, "LINE OFF") == 0) {
        if (Line_IsRunning() != 0U) {
            Line_Stop(HAL_GetTick());
        } else {
            Balance_SetLineMode(0U);
            Line_Disable();
        }
        Comm_SendText("OK LINE OFF\r\n");
    } else if (strcmp(text, "LINE RESET") == 0) {
        if (Balance_IsEnabled() == 0U) {
            Comm_SendText("ERR ENABLE first\r\n");
        } else {
            Line_Start(HAL_GetTick());   /* 复位滤波器与状态机，重新软起步 */
            Comm_SendText("OK LINE RESET\r\n");
        }
    } else if (strcmp(text, "LINE") == 0) {
        const LineStatus *l = Line_Get();
        char ack[120];
        (void)Telemetry_Format(ack, sizeof(ack),
                       "LINE EN=%u RUN=%u STA=%u M=%02X P=%d A=%u ST=%.1f SP=%.1f\r\n",
                       (unsigned)l->enabled, (unsigned)l->run_state,
                       (unsigned)l->state, (unsigned)l->mask,
                       (int)l->pos, (unsigned)l->active,
                       (double)l->steer, (double)l->speed);
        Comm_SendText(ack);
    } else {
        Comm_SendText("HELP: GET ENC STATUS PID SAVE E D START STOP ZERO SET LINE MODE "
                      "MAP MAPC MAPP MPOS MODE3 MILE MOTOR SPEEDTEST TURNTEST PIVOT\r\n");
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
    Comm_SendText("BalanceCar ready\r\n");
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
