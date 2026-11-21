#ifndef PHOTOELECTRIC_H
#define PHOTOELECTRIC_H

#include <stdint.h>

/* ============================================================================
 * 五路光电感知层（TCRT5000 + 74HC14，PB11~PB15，等间距平行布置）
 *
 * 电气极性（2026-11-15 实车实测）：
 *   白底（反射） -> 比较器输出 1
 *   黑线（吸收） -> 比较器输出 0
 *   硬件黑线位图 = ~raw & 0x1F，再按安装方向归一化为物理左右。
 *
 * 传感器编号：S1..S5 = bit0..bit4 = 车头从左到右。
 *   S1 最左(--)  S3 居中  S5 最右(++)
 *
 * 本模块只负责“感知”，不做赛道元素判断：
 *   1. 按固定周期采样，避免主循环抖动改变滤波时间常数；
 *   2. 每路做 3 取 2 多数表决，滤掉单次毛刺；
 *   3. 解算连续位置量 pos（加权质心，-100..100，右正）；
 *   4. 给出丢线、左右压边等基础标志，供 line_track 决策。
 * ==========================================================================*/

#define PHOTO_COUNT        5U
#define PHOTO_MASK_ALL     0x1FU

/* 采样周期：光电对管本身响应约 1ms，2ms 采样可兼顾噪声与延迟。
 * 3 帧多数表决因此带来约 4~6ms 的附加延迟，属于可接受范围。 */
#define PHOTO_SAMPLE_MS    2U

typedef struct {
    uint8_t  raw;        /* GPIO 原始值，bit0..4 = PB11..PB15，1=地面反射，未翻转 */
    uint8_t  mask;       /* 物理左到右 bit0..4，1=黑线；翻转安装时不等于 ~raw */
    uint8_t  active;     /* 压线路数：0 = 丢线 */
    int16_t  pos;        /* 连续位置：-100(最左) .. +100(最右)，0 = 居中 */
    uint8_t  lost;       /* 1 = 当前没有任何一路压线 */
    uint8_t  left_edge;  /* S1 压线 */
    uint8_t  right_edge; /* S5 压线 */
    uint32_t stamp_ms;   /* 最近一次有效采样时刻 */
    uint32_t samples;    /* 累计采样次数，用于诊断采样是否在跑 */
} PhotoState;

void Photo_Init(void);

/* 每个主循环调用；内部按 PHOTO_SAMPLE_MS 节流，可安全地高频调用。 */
void Photo_Update(uint32_t now_ms);

const PhotoState *Photo_Get(void);

#endif /* PHOTOELECTRIC_H */
