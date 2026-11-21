#include "photoelectric.h"
#include "app_config.h"
#include "main.h"

/* 光电板安装方向。
 *   0 = 正常：S1（bit0）在车头最左，权重 -2
 *   1 = 装反：光电板转 180° 装上去，S1/S5 物理左右对调，
 *             pos 符号和左右边沿判断一起翻转
 * 判据：把黑线放在车的「左半边」，pos 应该为「负」；
 *       放右半边应该为「正」。反了就把这里改成 1U。 */
/* 2026-11-18 实测：光电板转 180° 安装，物理最左对应 mask 的 bit4，
 * 因此置 1 让 pos 的符号恢复正常（线在左 → 负）。 */
#define PHOTO_POS_INVERT  1U

/* 位置权重：左 -2 .. 右 +2，单位是“相邻传感器间距”。
 * pos = 加权和 / 压线路数 * 50，映射到 -100..+100。 */
static const int8_t kWeight[PHOTO_COUNT] = {-2, -1, 0, 1, 2};

/* 3 帧滑动窗口，每路独立多数表决。 */
static uint8_t s_hist[3];
static uint8_t s_hist_idx;

static PhotoState s_state;
static uint32_t s_last_sample_ms;

static uint8_t bit_count(uint8_t v)
{
    uint8_t n = 0U;
    while (v != 0U) {
        n += (uint8_t)(v & 1U);
        v >>= 1U;
    }
    return n;
}

/* 3 取 2 多数表决：输入三帧黑线位图，输出滤波后的位图。 */
static uint8_t majority3(uint8_t a, uint8_t b, uint8_t c)
{
    uint8_t out = 0U;
    for (uint8_t i = 0U; i < PHOTO_COUNT; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        uint8_t n = (uint8_t)(((a & bit) != 0U) + ((b & bit) != 0U) + ((c & bit) != 0U));
        if (n >= 2U) {
            out |= bit;
        }
    }
    return out;
}

static int16_t centroid_pos(const uint8_t mask)
{
    int sum = 0;
    uint8_t n = 0U;

    for (uint8_t i = 0U; i < PHOTO_COUNT; ++i) {
        if ((mask & (uint8_t)(1U << i)) != 0U) {
            sum += kWeight[i];
            ++n;
        }
    }
    if (n == 0U) {
        return 0;
    }

    /* sum/n 的范围是 [-2,2]，乘 50 后落进 [-100,100]。
     * 例：仅 S3 -> 0；S2+S3 -> -25；S1 单压 -> -100。 */
    return (int16_t)((sum * 50) / (int)n);
}

void Photo_Init(void)
{
    s_hist[0] = 0U;
    s_hist[1] = 0U;
    s_hist[2] = 0U;
    s_hist_idx = 0U;

    s_state.raw = 0U;
    s_state.mask = 0U;
    s_state.active = 0U;
    s_state.pos = 0;
    s_state.lost = 1U;
    s_state.left_edge = 0U;
    s_state.right_edge = 0U;
    s_state.stamp_ms = 0U;
    s_state.samples = 0U;

    s_last_sample_ms = 0U;
}

void Photo_Update(uint32_t now_ms)
{
    /* 首次调用：把采样基准对齐到当前时刻。 */
    if (s_state.samples == 0U) {
        s_last_sample_ms = now_ms;
    } else if ((uint32_t)(now_ms - s_last_sample_ms) < PHOTO_SAMPLE_MS) {
        return;
    } else {
        s_last_sample_ms = now_ms;
    }

    /* PB11~PB15 连续排列，一次 IDR 读取即可拿到五路，保证同一时刻成像。 */
    uint8_t raw = (uint8_t)((GPIOB->IDR >> 11U) & PHOTO_MASK_ALL);
    uint8_t line = (uint8_t)((~raw) & PHOTO_MASK_ALL);   /* 1 = 黑线 */

    s_hist[s_hist_idx] = line;
    s_hist_idx = (uint8_t)((s_hist_idx + 1U) % 3U);

    uint8_t mask = majority3(s_hist[0], s_hist[1], s_hist[2]);
#if PHOTO_POS_INVERT
    /* 统一在感知出口翻转完整位图；pos、边沿、环岛判向使用同一物理左右。
     * raw 仍保留 PB11..PB15 电气顺序，便于查焊接。 */
    mask = (uint8_t)(((mask & 0x01U) << 4U) | ((mask & 0x02U) << 2U) |
                     (mask & 0x04U) | ((mask & 0x08U) >> 2U) |
                     ((mask & 0x10U) >> 4U));
#endif
    uint8_t active = bit_count(mask);

    s_state.raw = raw;
    s_state.mask = mask;
    s_state.active = active;
    s_state.pos = centroid_pos(mask);
    s_state.lost = (active == 0U) ? 1U : 0U;
    s_state.left_edge = (uint8_t)(mask & 0x01U);
    s_state.right_edge = (uint8_t)((mask & 0x10U) >> 4U);
    s_state.stamp_ms = now_ms;
    s_state.samples++;
}

const PhotoState *Photo_Get(void)
{
    return &s_state;
}
