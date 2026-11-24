#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdint.h>

/* 参数掉电保存。
 *
 * 存放位置是 Flash 最后一页（0x0800FC00，1KB）。链接脚本里 FLASH 长度
 * 已经从 64K 收到 63K，所以代码一旦长到这一页，链接会直接报错，不会悄悄覆盖。
 *
 * 保存内容：AppParams（param.c） + LineParams（line_track.c）。
 *
 * 使用方式：
 *   - 上电由 Settings_Init() 自动读取，有效就覆盖默认值；
 *   - 从"平衡中"退出到"停止"时由 Settings_Poll() 自动落盘，
 *     所以调完参数跑一趟再 DISABLE，值就记住了；
 *   - 也可以发 SAVE 命令手动保存。 */

void Settings_Init(void);

/* 每次 App_Poll 调用：检测"平衡中 -> 停止"的跳变并自动保存。 */
void Settings_Poll(void);

/* 立即把当前参数写入 Flash。1 = 成功。约阻塞 30~50ms，禁止在平衡中调用。 */
uint8_t Settings_Save(void);

/* 当前这套参数从哪来的：0 = 固件编译进去的默认值，1 = Flash 记录。
 * 为什么需要它：重新烧录固件只更新 param.c 里的默认值，上电时
 * Settings_Init() 会用 Flash 记录把它们盖掉 —— 表现就是"烧了新固件，
 * 参数还是老样子"。有了这个标志（PARAM 里的 SRC=）就能一眼分辨，
 * 不用再靠改 SETTINGS_VERSION 硬作废。 */
uint8_t Settings_GetSource(void);

/* 当前 SETTINGS_VERSION。回执里带上它，方便确认"固件版本和 Flash 记录是不是同一代"。 */
uint8_t Settings_GetVersion(void);

/* 恢复固件编译进去的默认值（Param_Init + Line_Init）并立即落盘。
 * 只在平衡关闭且未循迹时可用。返回 1 = 成功。 */
uint8_t Settings_LoadDefaults(void);

#endif /* SETTINGS_H */
