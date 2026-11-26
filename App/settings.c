#include "settings.h"
#include "balance.h"
#include "line_track.h"
#include "main.h"
#include "param.h"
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
#define SETTINGS_VERSION  14U

typedef struct {
    uint32_t  magic;
    uint32_t  version;
    uint32_t  size;       /* sizeof(AppParams) + sizeof(LineParams)，用于兼容旧记录 */
    AppParams app;
    LineParams line;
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
    return (uint32_t)(sizeof(AppParams) + sizeof(LineParams));
}

static uint8_t settings_valid(const SettingsRecord *r)
{
    if (r->magic != SETTINGS_MAGIC || r->version != SETTINGS_VERSION) {
        return 0U;
    }
    if (r->size != settings_payload_size()) {
        return 0U;
    }
    return (settings_hash(r, (uint32_t)offsetof(SettingsRecord, check)) == r->check) ? 1U : 0U;
}

void Settings_Init(void)
{
    const SettingsRecord *r = (const SettingsRecord *)SETTINGS_ADDR;
    s_source = 0U;
    if (settings_valid(r) == 0U) {
        return;                      /* 没有记录：保持 Param_Init / Line_Init 的默认值 */
    }
    memcpy(&s_rec, r, sizeof(s_rec));
    g_params = s_rec.app;
    *Line_GetParams() = s_rec.line;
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
    return (settings_valid((const SettingsRecord *)SETTINGS_ADDR) != 0U) ? 1U : 0U;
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
