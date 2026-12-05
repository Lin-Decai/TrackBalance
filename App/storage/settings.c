#include "settings.h"
#include "balance.h"
#include "line_track.h"
#include "main.h"
#include "param.h"
#include "segmented_track.h"
#include <stddef.h>
#include <string.h>

/* 最后一页。STM32F103C8 中容量产品，1KB 一页，共 64 页。
 * 链接脚本里 FLASH 已经收到 63K，所以这一页永远是空的。 */
#define SETTINGS_ADDR      0x0800FC00UL
#define SETTINGS_MAGIC     0x52414342UL   /* "BCAR"（小端） */
/* 2：删掉了 2026-11-22 那批环岛/直道判定的死参数，AppParams 变短 —— 旧记录按版本直接作废。 */
/* 4：2026-11-24 新增 M_ALAT / M_SPEEDMIN 并改了默认值（曲率限速）。
 * 5：2026-11-24 T_MAX 50 → 12（快弯里转向环顶限幅把车甩开）。
 * 6：2026-11-24 M_SPEED 10 → 6（直道 10 实测失控，冲出赛道）。
 * 7：2026-11-24 A_OFFSET 43 → 45、A_SOFT 0 → 20（实车跑通全程的配置）。
 * 8：2026-11-25 混合模式重做：新增 M_KHD（航向保持增益），AppParams 变长。
 * 9：2026-11-25 新增 M_DIF（差速限幅比，急弯转不过来时现场调）。
 * 10：2026-11-25 新增 T_GYR（转向环陀螺反馈比例，治缓弯分辨不出差速）。
 * 11：2026-11-25 新增 M_KPD / M_CSPD 并改默认值：M_KPOS 0.15 → 0.05
 *     （光电 P 项满偏 15 是差速限幅的 2 倍，弯里一帧就打满，这就是
 *     L05~L01 连续弯"反打右转"的来源）；T_MAX 12 → 16；
 *     AppParams 变长，旧记录必须作废。
 * 12：2026-11-25 新增 M_CPK（环岛相切点纠偏）；顺手把用户现场确认过的
 *     M_OSCALE 0.50 → 0.47、A_OFFSET 45 → 47 写进默认值，
 *     这样这次作废之后不用再手工补一遍。
 * 必须作废旧记录：Settings_Poll 在每次退出平衡时会自动落盘，
 * 所以 Flash 里一定存着上一版的参数。只改 param.c 的默认值不会生效
 * —— 被 Flash 记录盖掉，这一点已经踩过两次。 */
/* 13：2026-11-25 用户现场定死的一组：M_CSPD 0.55 → 0.65（弯里 3.3 → 3.9，
 *     治低速摇摆导致的后退）、M_KHD 0.15 → 0.25（00100 回正力度）、
 *     M_DIF 1.8 → 2.5（差速上限 10.8 → 15，让搜索的 ±8 能全额用上）。
 *     必须升版本才会覆盖 Flash 里的旧记录；代价是 M_OSCALE 的自动校准值
 *     会被重置成 0.47，跑完一圈会自动再校准回来。 */
/* 14：2026-11-26 用户现场定的一组（并加了拉直段穿越点检测）：
 *     M_SPEEDMIN 3.0 → 4.0（曲率限速地板抬高，治低速停顿后退）
 *     M_CSPD 0.65 → 0.75（弯里 3.9 → 4.5，内轮不掉到 0）
 *     M_KPOS 0.05 → 0.10（直道光电 P 项翻倍）
 *     M_LD 200 → 150（纯跟踪横向增益 ×1.8）
 *     M_KPOSE 0.15 → 0.25（位姿融合更快）
 *     M_KHD 0.25 → 0.35（00100 回正更强）
 *     升版本才能覆盖 Flash 里的旧记录；M_OSCALE 会重置成默认，跑一圈自动再校准。 */
#define SETTINGS_VERSION  38U
#define V37_VERSION 37U
#define V36_VERSION 36U
#define V35_VERSION 35U
#define V34_VERSION 34U
#define V33_VERSION 33U
#define V30_VERSION 30U
#define V29_VERSION 29U
#define V28_VERSION 28U
#define V28_MODE3_SIZE offsetof(Mode3Params, O390_BACK)
#define V27_VERSION 27U
#define V27_MODE3_SIZE offsetof(Mode3Params, O390_ANG)
#define V26_VERSION 26U
#define V26_MODE3_SIZE 324U /* Extra float for the retired pitch-rate gate. */
#define V25_VERSION 25U
#define V24_VERSION 24U
#define V24_MODE3_SIZE offsetof(Mode3Params, H3_PREMM)
#define V23_VERSION 23U
#define V23_MODE3_SIZE offsetof(Mode3Params, O3_UP)
#define V19_VERSION 19U

_Static_assert(V23_MODE3_SIZE == 284U && V24_MODE3_SIZE == 308U &&
               V27_MODE3_SIZE == 320U && V28_MODE3_SIZE == 328U,
               "saved mode 3 parameter prefixes must retain their layout");

/* Versions 15 and 16 share the layout before the search PWM field was added. */
#define V15_VERSION 15U
#define V16_VERSION 16U
#define V16_LINE_SIZE 336U
#define V17_VERSION 17U
#define V17_LINE_SIZE 340U
#define V18_VERSION 18U
#define V18_LINE_SIZE 352U
/* Version 14 had two line layouts, before and after adding L_EBFWD.
 * The ordinary tuning prefix is identical, and the ring parameters are
 * located relative to the end in both layouts. */
#define V14_LINE_SIZE          180U
#define V14_LINE_SIZE_EBFWD    184U
#define V14_TRACKING_SIZE      68U
#define V14_SPEED_OFFSET       32U
#define V14_RING_TAIL_SIZE     14U

_Static_assert(offsetof(LineParams, element_ms) == V14_TRACKING_SIZE,
               "ordinary tracking prefix must match version 14");
_Static_assert(offsetof(LineParams, speed_base) == V14_SPEED_OFFSET,
               "speed offset must match version 14");
_Static_assert(offsetof(LineParams, element_search_turn_duty) == V16_LINE_SIZE,
               "line parameter prefix must match versions 15 and 16");
_Static_assert(offsetof(LineParams, corner120_back_angle) == V17_LINE_SIZE,
               "line parameter prefix must match version 17");
_Static_assert(offsetof(LineParams, corner120_straight_back_speed) == V18_LINE_SIZE,
               "line parameter prefix must match version 18");
typedef struct {
    uint32_t  magic;
    uint32_t  version;
    uint32_t  size;       /* sizeof(AppParams) + sizeof(LineParams) + sizeof(Mode3Params)，用于兼容旧记录 */
    AppParams app;
    LineParams line;
    Mode3Params mode3;
    uint32_t  check;      /* 覆盖前面所有字节 */
} SettingsRecord;

/* 必须按字编程，所以记录长度得是 4 的倍数。 */
_Static_assert(sizeof(SettingsRecord) % 4U == 0U, "SettingsRecord must be word aligned");
_Static_assert(sizeof(SettingsRecord) <= 1024U, "SettingsRecord must fit in one page");

static SettingsRecord s_rec;   /* 放静态区，避免在栈上开一份 */
static uint8_t s_source;       /* 0 = 固件默认值，1 = Flash 记录（见 Settings_GetSource） */

/* FNV-1a 32 位，够用来发现"没写过/写坏了"。 */
static uint32_t settings_hash(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t h = 2166136261UL;
    for (uint32_t i = 0U; i < len; ++i) {
        h ^= (uint32_t)p[i];
        h *= 16777619UL;
    }
    return h;
}

static uint32_t settings_payload_size(void)
{
    return (uint32_t)(sizeof(AppParams) + sizeof(LineParams) + sizeof(Mode3Params));
}

static uint32_t settings_mode3_size(uint32_t version)
{
    return (version >= V29_VERSION && version <= SETTINGS_VERSION)
               ? (uint32_t)sizeof(Mode3Params) :
           version == V28_VERSION ? (uint32_t)V28_MODE3_SIZE :
           (version == V27_VERSION || version == V25_VERSION) ? (uint32_t)V27_MODE3_SIZE :
           version == V26_VERSION ? V26_MODE3_SIZE :
           version == V24_VERSION ? (uint32_t)V24_MODE3_SIZE :
           version == V23_VERSION ? (uint32_t)V23_MODE3_SIZE : 0U;
}

static uint8_t settings_valid(const SettingsRecord *r, uint32_t version, uint32_t line_size)
{
    if (r->magic != SETTINGS_MAGIC || r->version != version) {
        return 0U;
    }
    uint32_t extra = settings_mode3_size(version);
    if (r->size != sizeof(r->app) + line_size + extra) {
        return 0U;
    }
    uint32_t check_offset = (uint32_t)offsetof(SettingsRecord, line) + line_size + extra;
    uint32_t check;
    memcpy(&check, (const uint8_t *)r + check_offset, sizeof(check));
    return (settings_hash(r, check_offset) == check) ? 1U : 0U;
}

static uint8_t load_v14(const SettingsRecord *r)
{
    uint32_t line_size = r->size - (uint32_t)sizeof(r->app);
    if ((line_size != V14_LINE_SIZE && line_size != V14_LINE_SIZE_EBFWD) ||
        settings_valid(r, 14U, line_size) == 0U) {
        return 0U;
    }

    LineParams *line = Line_GetParams();
    const uint8_t *old_line = (const uint8_t *)&r->line;
    float base_speed = line->speed_base;
    float straight_speed = line->speed_straight;
    float ring_speed = g_params.ring_speed;
    g_params = r->app;
    if (g_params.ring_speed == 8.0f) {
        g_params.ring_speed = ring_speed;
    }
    memcpy(line, old_line, V14_TRACKING_SIZE);
    line->speed_base = base_speed;
    line->speed_straight = straight_speed;

    const uint8_t *old_ring = old_line + line_size - V14_RING_TAIL_SIZE;
    memcpy(&line->element_ring_deg, old_ring, sizeof(line->element_ring_deg));
    memcpy(&line->element_ring_entry, old_ring + 2U, sizeof(line->element_ring_entry));
    memcpy(&line->element_ring_speed, old_ring + 6U, sizeof(line->element_ring_speed));
    return 1U;
}

void Settings_Init(void)
{
    const SettingsRecord *r = (const SettingsRecord *)SETTINGS_ADDR;
    LineParams *line = Line_GetParams();
    uint32_t version = r->version;
    uint8_t before_search_pwm = version == V15_VERSION || version == V16_VERSION;
    uint32_t line_size = before_search_pwm ? V16_LINE_SIZE :
                         version == V17_VERSION ? V17_LINE_SIZE :
                         version == V18_VERSION ? V18_LINE_SIZE : (uint32_t)sizeof(*line);
    float search_angle = line->element_angle;
    float forward_angle = line->element_turn120;
    uint16_t back_ms = line->corner120.back_ms;
    uint16_t turn_ms = line->corner120.turn_ms;
    s_source = 0U;
    if ((before_search_pwm || version == V17_VERSION || version == V18_VERSION ||
         version == V19_VERSION || settings_mode3_size(version) != 0U) &&
        settings_valid(r, version, line_size) != 0U) {
        g_params = r->app;
        memcpy(line, &r->line, line_size);
        uint32_t mode3_size = settings_mode3_size(version);
        if (version == V26_VERSION) mode3_size = V27_MODE3_SIZE;
        if (mode3_size != 0U) {
            float center_gain = g_mode3.O3_HKP;
            float search_back = g_mode3.O3_LBACK;
            float search_back_ms = g_mode3.O3_LBMS;
            float search_pwm = g_mode3.O3_SPWM;
            float off_speed = g_mode3.O3_OFFSPD;
            float center_hold = g_mode3.H3_CTHOLD;
            float center_pwm = g_mode3.H3_CTPWM;
            float approach_mm = g_mode3.H3_PREMM;
            float approach_speed = g_mode3.H3_PRESPD;
            memcpy(&g_mode3, &r->mode3, mode3_size);
            if (version < V33_VERSION) g_mode3.O3_HKP = center_gain;
            if (version < V35_VERSION) g_mode3.O3_OFFSPD = off_speed;
            if (version < V36_VERSION) g_mode3.H3_CTHOLD = center_hold;
            if (version < V37_VERSION) g_mode3.H3_CTPWM = center_pwm;
            if (version < SETTINGS_VERSION) {
                g_mode3.H3_PREMM = approach_mm;
                g_mode3.H3_PRESPD = approach_speed;
            }
            if (version < V34_VERSION) {
                g_mode3.O3_LBACK = search_back;
                g_mode3.O3_LBMS = search_back_ms;
                if (g_mode3.O3_SPWM == 20.0f) g_mode3.O3_SPWM = search_pwm;
            }
        }
        if (version == V29_VERSION) {
            if (g_mode3.O390_BACK == 0.7f) g_mode3.O390_BACK = 3.0f;
            if (g_mode3.O390_BMS == 1000.0f) g_mode3.O390_BMS = 30000.0f;
        }
        if ((version == V29_VERSION || version == V30_VERSION) && g_mode3.O390_BMS == 10000.0f) {
            g_mode3.O390_BMS = 30000.0f;
        }
    } else if (load_v14(r) == 0U) {
        return;
    }
    if (version < V18_VERSION) {
        /* Preserve the 120° migration introduced in version 18. */
        line->element_angle = search_angle;
        line->element_turn120 = forward_angle;
        if (line->corner120.back_ms == 1800U) {
            line->corner120.back_ms = back_ms;
        }
        line->corner120.turn_ms = turn_ms;
    }
    if (version < V19_VERSION) {
        /* Convert the previous inner/outer wheel targets to speed and difference. */
        float outer = line->corner120.turn_speed;
        float inner = line->corner120.inner < outer ? line->corner120.inner : outer;
        line->corner120_forward_speed = 0.5f * (outer + inner);
        line->corner120_forward_steer = outer - inner;
    }
    if (version < V17_VERSION &&
        g_params.turn_out_max >= 1.0f && g_params.turn_out_max <= 100.0f) {
        line->element_search_turn_duty = g_params.turn_out_max;
    }
    /* 速度目标是运行期状态，不能跟着参数一起恢复，否则上电 ENABLE 就会自己跑。 */
    g_params.target_speed = 0.0f;
    s_source = 1U;
}

uint8_t Settings_GetSource(void)
{
    return s_source;
}

uint8_t Settings_GetVersion(void)
{
    return SETTINGS_VERSION;
}

uint8_t Settings_LoadDefaults(void)
{
    /* 回到 Param_Init / Line_Init 写死的默认值，然后立刻落盘 ——
     * 否则下一次 Settings_Poll 的自动保存会把握不住时机，
     * 用户以为"恢复了"，其实 Flash 里还是旧的。 */
    Param_Init();
    Line_Init();
    Mode3_Defaults();
    s_source = 0U;
    return Settings_Save();
}

uint8_t Settings_Save(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t page_error = 0U;
    const uint32_t *words = (const uint32_t *)&s_rec;

    memset(&s_rec, 0, sizeof(s_rec));
    s_rec.magic = SETTINGS_MAGIC;
    s_rec.version = SETTINGS_VERSION;
    s_rec.size = settings_payload_size();
    s_rec.app = g_params;
    s_rec.line = *Line_GetParams();
    s_rec.mode3 = g_mode3;
    s_rec.check = settings_hash(&s_rec, (uint32_t)offsetof(SettingsRecord, check));

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);

    memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = SETTINGS_ADDR;
    erase.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return 0U;
    }

    for (uint32_t i = 0U; i < (sizeof(s_rec) / 4U); ++i) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                              SETTINGS_ADDR + (i * 4U), words[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return 0U;
        }
    }

    HAL_FLASH_Lock();
    return settings_valid((const SettingsRecord *)SETTINGS_ADDR, SETTINGS_VERSION,
                          (uint32_t)sizeof(s_rec.line));
}

void Settings_Poll(void)
{
    static uint8_t was_enabled;

    uint8_t enabled = Balance_IsEnabled();

    /* 从"平衡中"退出到"停止"的那一刻落盘：这时电机已经停了，
     * 擦写一页（约 30~50ms）不会影响控制。 */
    if (was_enabled != 0U && enabled == 0U) {
        (void)Settings_Save();
    }
    was_enabled = enabled;
}
