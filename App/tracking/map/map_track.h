#ifndef MAP_TRACK_H
#define MAP_TRACK_H

#include <stdint.h>
#include "encoder.h"
#include "photoelectric.h"

/* ============================================================================
 * 预建图循迹（航位推算 + Pure Pursuit），可与五路光电闭环叠加。
 *
 * 与 line_track 是并列的两种循迹来源，输出同样的两种量：
 *   目标速差 steer（counts/10ms）+ 目标速度 speed（counts/10ms）
 * 由 app_main 按 MapMode 选择，balance.c 完全不参与选择。
 *
 * 三种模式：
 *   MAP_OFF     不使用（走 line_track 的纯感知循迹）
 *   MAP_OPEN    纯开环：只用里程+陀螺推算位姿，按路径走，不看线
 *   MAP_HYBRID  开环 + 光电闭环：地图给前馈，光电把横向偏差拉回 0
 *
 * ⚠ 符号约定（与 line_track 一致，必须实车验证）：
 *   steer > 0  → 左轮更快 → 车头右转（CW）
 *   pos   > 0  → 黑线在车右侧
 *   hd_deg     → 航向，逆时针为正（与陀螺 GZ>0 同向）
 * ==========================================================================*/

typedef enum {
    MAP_OFF = 0,
    MAP_OPEN,
    MAP_HYBRID,
    MAP_SEGMENTED
} MapMode;

#define MAP_MAX_PTS 96U   /* 路径点上限（RAM，每点 4 字节） */

typedef struct {
    uint8_t  mode;        /* MapMode */
    uint8_t  ready;       /* 1 = 有路径且已设起点 */
    uint8_t  finished;    /* 1 = 已走到路径末端 */
    uint8_t  running;     /* 1 = 已发车（MODE 只是选中来源） */
    uint8_t  rev;         /* 1 = 正在逆着点序走（上位机选了另一个环绕方向） */
    uint8_t  blocked;     /* 1 = 车头与路径方向夹角过大，已停止驱动（需重新摆位） */
    float    hd0_deg;     /* 最近一次 MPOS 下发的朝向（诊断：和当前航向对比就知道车有没有自己转） */
    uint16_t wp;          /* 当前前视点索引（诊断） */
    uint16_t total;       /* 路径点总数 */
    float    x_mm;        /* 推算位置 */
    float    y_mm;
    float    hd_deg;      /* 推算航向 */
    float    odo_mm;      /* 累计里程 */
    float    kappa;       /* 控制曲率（左偏量/Ld²，已限幅+低通）（诊断） */
    float    kappa_path;  /* 路径本身的几何曲率 1/mm（限速用，诊断） */
    float    tgt_d2;      /* 到前视点的距离平方 mm^2（诊断，看下标选对没有） */
    float    steer;       /* 输出：目标速差 */
    float    speed;       /* 输出：目标速度 */
    /* ---- 混合模式诊断 ---- */
    float    steer_ff;    /* 纯跟踪前馈（未叠加光电/阻尼） */
    float    steer_pos;   /* 本拍叠加的光电转向项 M_KPOS*pos */
    float    pose_corr;   /* 本拍位姿修正量（mm，带符号） */
    float    kappa_raw;   /* 低通前的原始曲率 */
    float    lm_fix;      /* 上一次地标（J1 十字 / J2 Y 口）对齐把位姿挪了多少 mm。
                           * 0 = 没对齐过或没触发。连续偏大说明里程比例不对，
                           * 是调 M_OSCALE 的直接证据。 */
    float    lost_mm;     /* 混合模式：本次丢线以来推算走过多少 mm。
                           * 0 = 这一拍看到线；>1000 时固件会停车（不再硬撑）。 */
    float    path_len;    /* 当前路径总长 mm（闭环一圈的弧长） */
    float    oscale;      /* 当前生效的 M_OSCALE（每跑完一圈会自动微调） */
    float    calib;       /* 上一圈实测的 路径长/推算里程，1.000 = 完全准。
                           * 跑完一圈后 M_OSCALE 会被乘上它并写回参数。 */
    /* ---- 直道/弯道分区诊断（2026-11-25）---- */
    uint8_t  zone;        /* 0 = 直道（光电闭环）, 1 = 弯道（纯预建图开环） */
    uint8_t  lm_kind;     /* 本拍识别到的地标类型：0 无 / 1 十字 / 2 Y口 /
                           * 3 120°折返横穿 / 4 直角。用来核对"这个弯到底
                           * 出的是什么位图"，掩码表和地标表据此调整。 */
    uint8_t  lm_armed;    /* 1 = 上一段直道确实在正中的线上跑稳过，地标才允许
                           * 修正位姿。0 = 车还没跑正，看到什么都不动。 */
    float    pos_meas;    /* 本拍光电横向偏差（-100..+100，正 = 线在右）。
                           * 光电闭环那一支给它的是扣掉死区后的值；
                           * 那一支不跑时给的是"最后读数" s_pos_hold（纯诊断），
                           * 所以它在开环段也有值，不能当"光电在参与"用。 */
    float    head_int;    /* 航向积分 s_head（度）。它是 M_KHD 那一项的输入，
                           * 弯道里如果一直在长，说明"攒下的转角"在把车往反方向扳。 */
    /* ---- 环岛相切点诊断（2026-11-25）---- */
    uint8_t  assist;      /* 1 = 本拍在用户指定的光电辅助区里（光电参与） */
    uint8_t  cp_win;      /* 1 = 本拍位姿落在某个环岛相切点的窗口里 */
    float    cp_fix;      /* 相切点这一拍补了多少 counts/10ms（诊断） */
    uint16_t blind_ms;    /* 连续全白的毫秒数（不限区段，每拍都计） */
    /* ---- 伪丢线 / 搜索 / 分区（2026-11-25 第2批诊断）---- */
    uint8_t  false_lost;  /* 1 = 本拍判成"伪丢线"：带子卡在两个探头之间，
                           * 光电环继续跑、不判丢线、不触发搜索。
                           * 判据是上一帧不是最外侧那一路（|pos_hold| < 100）。 */
    uint8_t  zbits;       /* 本拍所在段的位掩码：bit0 拉直开环 / bit1 弯道 /
                           * bit2 辅助区。核对"为什么这一段是开环"用。 */
    int8_t   search_dir;  /* 丢线搜索：0 没在搜索 / +1 往右 / -1 往左 */
    uint16_t search_ms;   /* 本次搜索已持续多少 ms（8000 超时交回地图） */
    float    pos_rate;    /* pos 每拍的增量（低通），伪丢线外推用的趋势 */

} MapStatus;

void     Map_Init(void);

/* ---- 模式与路径（由蓝牙命令调用）---- */
void     Map_SetMode(MapMode m);

/* 内置图切换：0 = 正式赛道，1 = 80x120 小矩形调试图 */
void     Map_SetTrack(uint8_t sel);
uint8_t  Map_GetTrack(void);
MapMode  Map_GetMode(void);

/* 发车闸门：MODE 只负责"选来源"，真正开始走要 START。
 * 这样可以先把车放好、点好位姿、确认 MAP 数值都对了，再发车。
 * 返回值：0 = 发车成功；1 = 没有可用路径（RDY=0）；2 = 车头朝向与路径方向不符（BLK=1）；
 *         3 = 上一轮已走到终点（FIN=1，需重新 MPOS 摆位）。
 * 失败时不会置 running，调用方必须把原因回给上位机 ——
 * 否则"点了发车、OK START、车却一动不动"（SP=0 STEER=0 BLK=1）会让人误判成循迹算法坏了。 */
uint8_t  Map_RunStart(void);
void     Map_RunStop(void);
uint8_t  Map_IsRunning(void);

/* 环绕方向由车头朝向自动判断，不需要额外参数。
 * 上位机的"顺时针/逆时针"开关只是把 MPOS 的朝向取成路径切线的反向。 */
void     Map_ClearPath(void);
uint8_t  Map_AddPoint(int16_t x_mm, int16_t y_mm);
void     Map_SetPose(int16_t x_mm, int16_t y_mm, float hd_deg);

/* ---- 每 10ms 控制拍调用 ---- */
/* yaw_dps：偏航角速度（°/s，逆时针为正），调用方传 Imu_GyrToDps(gz) */
void     Map_Step(const PhotoState *photo, const EncoderState *enc,
                  float yaw_dps, uint32_t now_ms);

const MapStatus *Map_Get(void);
float    Map_CenterTurnPwm(void);

/* 里程标定：清空累计计数，用于"推车 1 米、读计数" */
void     Map_ResetOdometer(void);
float    Map_GetOdoMm(void);
/* 自清零以来的**原始编码器计数**（左右平均累加），不做任何换算 */
float    Map_GetOdoCounts(void);

#endif /* MAP_TRACK_H */
