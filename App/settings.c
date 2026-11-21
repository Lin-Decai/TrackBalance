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
#define SETTINGS_VERSION   1U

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
    if (settings_valid(r) == 0U) {
        return;                      /* 没有记录：保持 Param_Init / Line_Init 的默认值 */
    }
    memcpy(&s_rec, r, sizeof(s_rec));
    g_params = s_rec.app;
    *Line_GetParams() = s_rec.line;
}

uint8_t Settings_HasSaved(void)
{
    return settings_valid((const SettingsRecord *)SETTINGS_ADDR);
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

uint8_t Settings_Erase(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t page_error = 0U;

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
    HAL_FLASH_Lock();
    return 1U;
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
