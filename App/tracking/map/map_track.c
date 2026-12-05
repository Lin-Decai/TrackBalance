#include "map_track.h"
#include "comm.h"       /* 临时 RV 诊断行 */
#include "param.h"
#include "segmented_track.h"
#include <math.h>
#include "telemetry_format.h"      /* 临时 RV 诊断行 */
#include <string.h>

/* ============================================================================
 * 预建图循迹实现
 *
 * 数据来源：编码器（里程）+ 陀螺 Z 轴（航向）+ 可选五路光电（横向修正）
 * 控制律  ：Pure Pursuit（差速底盘版）
 *
 * 每拍的顺序：
 *   1. 位姿推算：Δs(计数) → Δs(mm) → 按当前航向投影到 x/y；航向由陀螺积分
 *   2. 找前视点：沿路径往后找第一个与车距离 >= Ld 的点
 *   3. 曲率   ：κ = 2·sin(α)/L，α = 到前视点的方位 − 当前航向
 *   4. 角速度 ：ω = v·κ，再换成左右轮速差：Δv = ω·轮距
 *   5. 换成目标速差（counts/10ms）：steer = −Δv·cpm/100
 *   6. 开环+闭环时叠加光电横向修正：steer += Kpos · pos
 *   7. 按曲率减速
 *
 * 符号：ω > 0 是逆时针（左转）。固件里 steer > 0 是左轮更快、车头右转（顺时针），
 *       所以第 5 步 steer 要加负号，偏航阻尼取 +Kyaw*GZ。
 * ==========================================================================*/


/* ---- 三角函数查表（不用 libm：sinf/cosf/atan2f 会多占 9KB Flash）----
 * 0..90° 共 64 段，线性插值，分辨率 1.4°，误差 < 0.05%。 */
static const int16_t kSinQ[65] = {
         0,    804,   1608,   2410,   3212,   4011,   4808,   5602,
      6393,   7179,   7962,   8739,   9512,  10278,  11039,  11793,
     12539,  13279,  14010,  14732,  15446,  16151,  16846,  17530,
     18204,  18868,  19519,  20159,  20787,  21403,  22005,  22594,
     23170,  23731,  24279,  24811,  25329,  25832,  26319,  26790,
     27245,  27683,  28105,  28510,  28898,  29268,  29621,  29956,
     30273,  30571,  30852,  31113,  31356,  31580,  31785,  31971,
     32137,  32285,  32412,  32521,  32609,  32678,  32728,  32757,
     32767,
};

static float sin_q(float r)          /* r: 0..90 度 */
{
    float t;
    int i;
    float f;
    if (r <= 0.0f) {
        return 0.0f;
    }
    if (r >= 90.0f) {
        return 1.0f;
    }
    t = r * (64.0f / 90.0f);
    i = (int)t;
    f = t - (float)i;
    return ((float)kSinQ[i] + (f * (float)(kSinQ[i + 1] - kSinQ[i]))) * (1.0f / 32767.0f);
}

static float sin_deg(float d)
{
    float a = Mode3_WrapDegrees(d);
    int q;
    float r;

    if (a < 0.0f) {
        a += 360.0f;
    }
    if (a >= 360.0f) {
        a -= 360.0f;
    }
    q = (int)(a / 90.0f);
    r = a - ((float)q * 90.0f);
    switch (q) {
    case 0:  return sin_q(r);
    case 1:  return sin_q(90.0f - r);
    case 2:  return -sin_q(r);
    default: return -sin_q(90.0f - r);
    }
}

static float cos_deg(float d)
{
    return sin_deg(d + 90.0f);
}


#define MAP_FINISH_MM 60.0f    /* 开链路径：距末点这么近就认为走完了 */
/* 差速 / 平均速度 上限。1.0 = 允许内轮完全停转，此时最小转弯半径 = 轮距 = 195mm。
 * 原来 0.8（半径 244mm）在 J1 那种 400mm 内要转 90 度的位置不够用，
 * 实测车切内道后前视点甩到对侧，越纠越偏。 */
/* 差速上限。这是"能不能转过这个弯"的硬约束：
 *   半径 = 轮距 × 速度 / 差速  ->  差速 = 轮距 × 速度 / 半径
 * 小图 90 度直角要 R≈250mm，速度 5.7 时需要差速 4.7；
 * 0.7 的比值把差速钳在 0.7×5.7=4.0，再叠加打滑，实测半径到 570mm，
 * 转 90 度要跑 2 米，于是越转越偏、最后绕一圈。
 * 放到 1.3 -> 上限 7.4，削掉打滑后实际约 300mm，能过直角。
 * 代价：内轮会短暂反转，靠平衡环自己扛；S_MAX 已降到 8，风险可控。 */
/* 差速限幅比已改成运行时可调 M_DIF（急弯转不过来时用户要能现场调）。 */

/* 曲率上限：半径不小于 250mm。
 * 实测 Ld=80 时，偏 100mm 就能算出 κ=0.031（半径 32mm），换算成速差要 ±22，
 * 被 0.8×speed 削到 ±2.9 —— 请求量是允许量的 8 倍，"一出手就满舵"，
 * 车必然冲过头再反向满舵，表现为左右甩。
 * 而本车物理最小半径就是 轮距/0.8 ≈ 244mm，算得再大也做不到，所以直接截断。 */
#define MAP_KAPPA_MAX (1.0f / 180.0f)   /* 允许请求更小的半径（与上面的差速上限匹配） */

/* 前视距离 = 每单位轮速对应的毫米数 × 轮速，上限由 M_LD 决定。
 * 13.0 是 2026-11-22 在 M_SPEED=8 时定的（8×13≈104mm）；
 * 2026-11-24 放到 30：13 会让 M_SPEED≤6 时的乘积落进 100mm 下限，
 * 使 M_LD 完全失效、比例段缩到 ±28mm（详见第 2 节 Ld 处的注释）。 */
#define MAP_LD_PER_COUNT 30.0f
#define MAP_LD_MIN_MM    100.0f
#define MAP_KAPPA_ALPHA   0.25f   /* 曲率低通，约 40ms 时间常数 */

/* 最近点搜索窗口（段）。见 Map_Step 第 2 节：
 * 全局扫描 kFull 的 342 段在 72MHz 软浮点下约 4ms，占 10ms 控制周期四成；
 * 车每拍只前进 1~2mm，以上一次的段号为中心开窗口就够。 */
#define MAP_SEARCH_WIN   12U
/* 窗口内的最近点仍远于这个距离（mm）就认为位姿跳了，退回全局扫描。 */
#define MAP_SEARCH_FAR   400.0f

/* 路径曲率拟合的半窗长（mm）。见 map_path_kappa：
 * 300mm 的窗口约等于 5~6 个路径点，能滤掉描点锯齿，又不会把直角抹平。
 * 同时也是"提前减速"的提前量。 */
#define MAP_CURV_WIN     150.0f
/* 目标速度的上下斜率（counts/10ms 每拍）。
 * 减速要比加速快：进弯前必须及时降下来，出弯慢慢加。
 * 但 0.50 太狠了 —— 从 10 降到 4 只要 120ms，速度环等于一脚急刹，
 * 车身前后摔一下、轮子瞬间卸载打滑，转向环随即顶限幅把车甩开
 * （2026-11-24-194448 L04 处就是这样炸的）。放到 0.25，降速时间翻倍。 */
#define MAP_SPEED_SLEW_UP   0.12f
/* 2026-11-25：0.25 → 0.15。实测 10:17:25 / 10:18:02 两次"后退"都紧跟在
 * SP 由 6.0 掉到 3.3 的那一拍（SL/SR 直接变负、PL/PR 变正占空比）。
 * 目标速度掉得太急，速度环把倾角目标往后打，车就被推着倒退一下。
 * 放缓下降斜率，进弯的减速摊到更长的时间里。 */
#define MAP_SPEED_SLEW_DN   0.15f

/* ---- 路径切向表 ----
 * 只用来做一件事：全局重扫时排除"车头根本不可能朝向"的段。
 * 位姿沿路径漂几百毫米后，纯按距离最近的段可能落在相邻另一条腿上
 * （平行赛道间距只有 300~500mm），一吸错腿车头与切向夹角 >75°，方向保护
 * 直接停死 —— 2026-11-24 21:37 那次就是 WP 从 129 一步跳到 149、BLK=1。 */
#define MAP_TAN_MAX      400U    /* 切向表容量：内置大图 343 点，留余量 */

/* ---- 混合模式（MODE 2）控制结构 ----
 * 分工：
 *   地图 → 前馈（路径几何曲率 κ_path）+ 航向基准（路径切向）+ 沿路径进度
 *   光电 → 横向误差（唯一可信的绝对位置来源）
 * 前馈**不能**用纯光跟踪那个 κ = 2·left/Ld²：它里面已经含了横向偏差和
 * 航向偏差的修正量（κ = κ_path + 2e/Ld² + 2θ/Ld），再叠加光电就是同一个
 * 误差纠了两遍，增益算不清、弯道处互相打架。 */
#define MAP_POS_DEAD      20.0f   /* pos 死区：只有线居中（00100 类）才置零 */
/* pos 的量纲换算：pos 的单位是"传感器间距"，±100 = ±2 个间距。
 * 五路 TCRT5000 的间距约 12mm，所以每个 pos 单位约 0.25mm（±100 ≈ ±25mm）。
 * 这个值只影响位姿修正的【量程】：偏小只会让位姿的稳态横向偏移按比例缩，
 * 不会发散（修正已经是闭环的）。真要准，把车摆成线压在最外侧探头上量一下。 */
#define MAP_POS_MM         0.25f
/* ---- 位姿横向融合的权重与限幅（方案 A，2026-11-26）----
 * 光电只通过位姿进入控制环；下列权重决定"这一拍多信任光电"。 */
#define MAP_KPOSE_TRUST    1.0f   /* 普通闭环直道 */
#define MAP_KPOSE_BOOST    2.0f   /* 相切点窗口 / 光电辅助区 */
#define MAP_KPOSE_CORNER   0.5f   /* 普通弯道（pos 在弯里没那么可信） */
#define MAP_KPOSE_MAX_CORR 2.0f   /* 每拍最多挪多少 mm，防止离散读数把位姿拽飞 */

/* ---- 光电"饱和累积"（2026-11-26 方案 A 的补丁，用户要求）----
 * 五路光电的物理量程只有 ±25mm（最外一路在 ±24mm），|pos|=100 就顶格了。
 * 融合把位姿拉到 ±25mm 就收敛，PC 掉回 0，纯跟踪随后只出 ~1.3 counts ——
 * 这就是"偏了却看不到纠偏"的结构性原因。
 * 做法：|pos| 到饱和区（≥90）就认为真值已经超出量程，按限速继续累积一个
 * "扩展量"加到测量值上；一旦 |pos| 掉出饱和区（说明纠偏起作用了）就按
 * 时间常数回落。三条约束缺一不可，否则就是 2026-11-25 10:06 那次
 * "位姿被一路推出赛道"的老 bug：
 *   ① 只在饱和时累积（不饱和时 pos 本身是绝对量，不需要外推）
 *   ② 限速 20mm/s（不是每拍无脑加）
 *   ③ 总量封顶 100mm，并随时间回落
 */
#define MAP_POS_SAT        90
#define MAP_POS_EXT_RATE   0.02f  /* mm 每 ms（= 20mm/s） */
#define MAP_POS_EXT_DECAY  0.98f  /* 每拍（10ms）回落系数，τ≈0.5s */
#define MAP_POS_EXT_MAX    100.0f /* 扩展量上限 mm */
/* ---- 航向误差回正（2026-11-26 用户要求"00100 反打要看得见"）----
 * 用【车头相对路径切向的夹角】直接回正，而不是靠 s_head 那个滞后的积分。
 * 只按 (1-|pos|/100) 的权重出力，所以它不可能 windup：一推离中心自己就衰减。 */
#define MAP_KHDPOSE        0.6f   /* counts / 度 */
#define MAP_HD_TERM_MAX    3.0f   /* 这一项的出力上限 counts */
/* 光电偏差的 D 项已改成参数 M_KPD（原来硬编码 0.06，一帧跳变就打 12 counts）。 */
/* 航向保持的启用门限：路径曲率小于这个才认为"地图切向可信"。
 * 地图轨迹在直角处被平滑成了圆弧（R≈80~150mm），弯道里的切向是个中间角，
 * 拿它当目标会把车往错的方向扳 —— 所以弯道里门控关掉，只靠光电。 */
/* ---- 探头间隙：黑带正好落在两个探头之间时位图会是 00000 ----
 * 光电直接间距比黑带宽度大，这种情况是常态，不是真丢线。
 * line_track.c 的做法是：间隙期间保持上一次位置、继续跑 PD，
 * 真正判丢线要连续 lost_ms(120ms) 看不到线。这里照抄同一套。 */
#define MAP_GAP_MS        120U
#define MAP_MODE3_GAP_MS  15000U
/* ---- 伪丢线（2026-11-25 用户要求）----
 * 带子在两个探头之间时五路全白。只要上一帧【不是】最外侧那一路（±100），
 * 车就不可能在带子外面 —— 所以这种 00000 一律不判丢线，光电环继续跑。
 * 位置用最近帧的趋势外推，外推量夹在 ±MAP_FALSE_SPAN：带子跨过一个探头
 * 就一定会被看到，所以真值一定在 pos_hold 两侧各一个探头间距以内。
 * 外推窗口 400ms（用户指定），之后保持、不再往前推。 */
#define MAP_FALSE_LOST_WIN_MS 400U
#define MAP_FALSE_SPAN        25.0f
#define MAP_POS_RATE_LP       0.5f
/* 伪丢线的【总时长上限】。2026-11-25 用户："要是它是致命的那改掉吧"。
 * 为什么必须有上限：光电是三帧多数表决，横向跑得快的时候采样序列可能是
 *   S2 → 全白 → 全白
 * 多数表决直接给 00000，最外侧那一路（10000/00001）一次都没被记到。
 * 这时"上一帧不是 ±100"的判据会把一次真丢线【永久】当成伪丢线：
 * 不搜索、不降速、位置拿外推值硬撑 —— 表现就是"丢线后一点动作都没有"。
 * 带子卡在两个探头之间不可能持续 1.5 秒（车在动），超过就按真丢线处理。 */
#define MAP_FALSE_MAX_MS      1500U
/* 纠偏动作锁存的最长时间：超过就交回地图，防止"回不正"时一直咬着不放。 */
#define MAP_CP_LATCH_MS       2000U
/* 拉直段里全白的规则纠偏量（counts/10ms）。用户 2026-11-25："力度给大点，
 * 不然一直没现象"。拉直段里地图只要走直线（前馈≈0），所以这里直接接管，
 * 6.0 约是差速限幅（6.0×2.5=15）的 40%，肉眼和日志都很清楚。 */
#define MAP_OPEN_FIX_AMP      6.0f
/* ---- 车头朝向积分（参数直接抄 line_track.c，两边行为要一致）---- */
#define MAP_HEAD_MAX        180.0f
/* 回正种子封顶（°，2026-11-25 用户指定 40）。
 * 40° × M_KHD(0.15) ≈ 6 counts，约差速限幅的一半；再大就不是"回正"是"甩头"。 */
#define MAP_REBOUND_MAX_DEG  40.0f
#define MAP_HEAD_LEAK       0.995f   /* 居中时泄漏，τ≈2s */
#define MAP_HEAD_CURVE_DECAY 0.95f   /* 过弯 400ms 后衰减，τ≈200ms */
#define MAP_HEAD_CURVE_POS  75.0f
#define MAP_HEAD_CURVE_MS   400U
/* 航向积分前的处理。实测 2026-11-25：车在直道 M34→M35 上明明走得正，
 * 估算航向却在 500mm 内摆了 +25°/-20°，可视化里的箭头当然对不上。
 * 陀螺原始 Z 轴在跑动中是非常尖的（±20~30°/s 的尖峰），
 * 直接 100Hz 积分等于对噪声做随机游走。两步处理：
 *   ① 一阶低通（α=0.35，约 25ms 时间常数）压掉尖峰；
 *   ② ±2°/s 死区（21 届多支队伍的通行做法），把残余零偏也一起吃掉 —— 
 *      实测直道上估算航向以约 1.3°/s 匀速漂移，正是零偏没标干净。
 * 注意只用在这条积分上：偏航阻尼、航向保持仍然用原始 yaw_dps，响应才够快。 */
#define MAP_YAW_LP          0.35f
#define MAP_YAW_DEAD        2.0f
/* 航向保持还要求"线基本居中"。原来卡死 e==0（只有 pos 恰好为 0 才算），
 * 实测直道上 pos 大多数时间是 ±25/±50，结果这一项几乎一次都没生效 ——
 * 用户反馈"看不到 00100 回正的现象"就是这个原因。放宽到 ±30（约半个探头）。 */
#define MAP_HD_POS_MAX   30.0f
/* 前馈权重随路径曲率衰减：直道 1.0，角点区 0.4。
 * 地图轨迹在直角处被平滑成 R≈80~150mm 的圆弧，实地是直角 ——
 * 弯里地图的曲率既偏大又偏早，全权重会和光电打架；直道地图完全可信。
 * 这也是调研里各队的通行做法：角点区把主导权交给光电，前馈退成辅助。 */
#define MAP_FF_K1        0.0010f  /* R=1000mm 以上：前馈全权重 */
#define MAP_FF_K2        0.0040f  /* R=250mm 以下：前馈降到 MAP_FF_CORNER */
#define MAP_FF_CORNER    0.40f

/* ---- 弯道里光电不参与控制（本车光电板在正下方，看到弯就已经晚了）----
 * 这台车的光电板装在小车正下方，不像别的车用横杆伸到车头前 ——
 * 等五路压到弯，车头其实已经开过转折点了，靠它决定"什么时候转"必然转晚。
 * 所以弯道里转向和位姿修正全部交给预建图开环，光电只保留【地标检测】
 * 这一个用途（检测到 Y 口/十字时反过来校准地图，见 map_landmark_fix）。
 *
 * 正式赛道不用这个门限判弯，改用生成器离线标好的 kFullZone 分区表
 * （见 map_seg_corner）。这个门限只剩小赛道（80x120 调试矩形）在用。
 * 0.0025（R=400mm）太松：平滑后路径曲率峰值只有 0.0021（R≈480mm），
 * L 环整个漏掉，光电一直在弯里纠偏 —— 2026-11-25 的"反打右转"就是这么来的。 */
#define MAP_PHOTO_KAPPA_GATE 0.0015f

/* ---- 地标（交叉点）----
 * 坐标直接取自 tools/track/track.json 的 junction_nodes，单位 mm。
 * 这些点在 kFull 里会出现 1~2 次（环岛进出共用同一个交点）：
 *   J1 十字：idx 0/342(s=0) 与 idx 306(s=15253)
 *   J2 Y 口：idx 218(s=10864) 与 idx 255(s=12701)
 * 检测到特征时，选"离当前段号最近"的那一次来对齐，不会吸到另一条腿上。 */
/* 地标表由 tools/track/round_corners.py 生成（kFullLm），坐标已经吸附到
 * kFull 的采样点上。kind：
 *   1 十字（4~5 路全压）         J1
 *   2 Y 口（两段线中间有洞）      J2
 *   3 120° 折返横穿点            拉直段上的中间节点：车是直着穿过去的，
 *                                五路板只压得到 1~2 路
 *   4 直角 / 急弯                斜着横切，压得到 2~3 路并且压在外侧
 *
 * 3 和 4 分开是为了让"特征"和"地标"互相验证：在直角处看到 01100 不算数，
 * 在折返处看到 11100 也不算数。这是用户 2026-11-25 提的要求。 */
#define MAP_LM_MIN_MM   40.0f   /* 小于这个当噪声，不动 */
/* 【必须确实在地标附近才认】位姿离地标超过这个距离，就把这次特征当成误检，
 * 一律不动。原因：4~5 路全压（宽线、斜穿、反光）和"两段线有洞"在其他地方
 * 也会零星出现，一旦在离地标很远的地方拉位姿，等于把地图拽飞。
 * 这个值同时也是允许的最大修正量。
 * 角点（3/4）比十字/Y 口收紧到 250mm：全赛道有 21 个角点，密度高得多，
 * 400mm 的门会把相邻两个角点的识别区叠在一起。 */
#define MAP_LM_GATE_MM  400.0f
#define MAP_LM_GATE_CORNER_MM 250.0f
#define MAP_LM_WIN_SEG   22U    /* 地标出现点离当前段号超过这么多段就不认 */
/* 连续几拍都看到同一种特征才算数：单帧反光/毛刺不算 */
#define MAP_LM_DEBOUNCE    2U

/* ---- 前置条件：上一段直道必须真的在正中的线上跑稳过 ----
 * 用户 2026-11-25："他们的前提都是 上一段最近的直线循迹 能保持在00100
 * 一定时间（说明是正的循迹）否则不做此判定；我感觉环岛y和十字也需要这个判定"。
 * 目的：把"车其实已经歪了、只是某几路碰巧亮了"和"车正对着线、前面确实是个
 * 路口"区分开。没跑正的时候宁可不动位姿 —— 错的修正比不修正更糟。
 * 只统计【直道 + 看得到线 + 居中】的时间；进弯道/拉直段后冻结不清零，
 * 这样"进弯前已经对准"的资格能延续到弯里的地标上。 */
#define MAP_LM_ARM_MS   300U    /* 直道居中累计多久才算"跑正了" */
#define MAP_LM_CENTER_POS 10    /* |pos| 小于这个算居中（pos 量程 ±100） */

/* ---- 环岛相切点纠偏（2026-11-25 用户要求）----
 * 两个环岛的原始黑带是折线，固件跑的平滑线只在每条边的中段和它重合。
 * 那几个重合点就是"相切点"：车跑到那里时，循迹正常的话五路应该报 00100。
 * 所以在相切点做一次判定：
 *   |pos| 在死区里（00100）       → 跑得好，什么都不做，继续开环
 *   偏出去了（01000/01100/...）   → 按偏差幅度成比例地补一下
 *   全白 00000                    → 彻底跑偏。弯道里跑偏几乎总是跑外，
 *                                   往弯心补，力度随丢线时间增长
 * 只在这几个窗口里动作，其余路段完全不动 —— 不会变成"弯道里偷偷开环"。 */
/* 相切点前后各几段（1 段约 50mm）算在窗口内。
 * 2026-11-25 从 3 改成 8：相切点落在每条边的中段（seg 314/319/325/0），
 * 顶点 L01 在 seg 333 —— ±3 只覆盖到 328，329~341 整段是盲区，
 * 正是车全白（B=00 连续 12 秒）切内道的地方。±8 之后相邻窗口首尾相接，
 * 两个环岛被连续覆盖。 */
#define MAP_CP_WIN       8U
#define MAP_CP_DEAD      12     /* |pos| 小于这个算 00100，不干预 */

/* ---------- 纠偏的两道上限（2026-11-25 第3版）----------
 * 实测 15:11 日志：M_CPK=0.05 时一个离散的 POS=±100 就给 ±5.0，
 * 而差速限幅只有 ±10.8；它和地图转向方向相反时直接把弯抵掉一半：
 *   WP=5  STF=-4.9 → ST=-1.9（抵掉 62%）
 *   WP=7  STF=-6.5 → ST=-3.2（抵掉 51%）
 *   WP=98 STF=+6.5 → ST=+3.7（抵掉 43%）
 * 五路光电只有 5 个离散读数，不该有权掐掉一个弯的转向。 */
/* 2026-11-25 第2次加倍（用户："纠偏的力度还是好弱"）：2.0 → 4.0。
 * 直道上 |steer|≈0，反向保护的下限就是这里的 OPPOSE_MIN，所以下限同步 ×2，
 * 否则直道上的加倍会被下限吃掉、完全看不出来。 */
#define MAP_CP_MAX         4.0f   /* 绝对上限 counts/10ms */
#define MAP_CP_OPPOSE_FRAC 0.4f   /* 与地图转向相反时，最多抵掉 |steer| 的这么多 */
#define MAP_CP_OPPOSE_MIN  2.0f   /* 但至少留这个反向权限（直道上 steer≈0 时仍能纠） */
/* 读数可信度那一套（突破反向上限 / 纠偏接管转向）已于 2026-11-25 停用，
 * 见 5'' 里"上限②"的注释。 */

/* ---------- 丢线搜索：照抄 line_track.c:776-819（2026-11-25 第5版）----------
 * 光电模式已经实车跑通的找线逻辑，混合模式原样搬过来：
 *   方向   = 丢线前最后一帧的 pos（pos>0 线在右 → 往右找；≤死区时默认往右）
 *   转向   = 【接管】地图转向，固定大差速一直朝那个方向转（画一个圆）
 *   翻向   = 以进入搜索那一刻的推算航向为基准，转够 80°/135° 翻【一次】
 *   结束   = 看到线就交回地图；8s 还找不到也交回地图（不停车，用户要求）
 * 为什么"一直朝一边转"能找到线：转弯半径只由差速决定，车会沿同一条圆走，
 * 圆的整个周长都会被扫过一遍；万一方向判反，翻一次向再扫一遍。 */
#define MAP_SEARCH_ON_MS      120U   /* = 探头间隙：一过间隙就开始找 */
/* 搜索差速 counts/10ms。光电模式是 28（约 3.5×base）。
 * 2026-11-25 用户要求"找线力度也扩大一倍"：4.0 → 8.0。
 * 注意实际会被差速限幅卡住：弯里 SP=3.3、M_DIF=1.8 → 上限 5.94，
 * 所以有效值是 5.94（比原来的 4.0 强 48%），搜索期间等于"打满差速"。
 * 想再狠只能现场把 M_DIF 加大（1.8 → 2.4 时上限变 7.9）。 */
#define MAP_SEARCH_AMP        8.0f
#define MAP_SEARCH_FLIP_GENTLE 80.0f /* 普通弯：转过 80° 翻向 */
#define MAP_SEARCH_FLIP_SHARP  135.0f/* 尖角/直角：转过 135° 翻向 */
#define MAP_SEARCH_TIMEOUT_MS 8000U  /* 找这么久还看不到线 → 交回地图 */
/* |地图转向| 超过这个就认为"这一段本来就在转弯"，搜索不许反着来。
 * 实测 2026-11-25-17:53：WP=107 路径要 +6.5，搜索把它换成 +4.0，
 * 紧接着转头 80° 翻向成 -4.0 —— 用户看到的是
 * "M15 转一半莫名不转、还稍微反了一下，过一会才继续转"。 */
#define MAP_SEARCH_MAP_MIN   3.0f

/* 地标类型，和 kFullLm 的第三列对应，也用于 map_landmark_kind 的返回值 */
#define MAP_LM_CROSS       1U   /* 十字：4~5 路全压 */
#define MAP_LM_Y           2U   /* Y 口：两段线、中间有洞 */
#define MAP_LM_CORNER120   3U   /* 120° 折返横穿点：中间 1~2 路 */
#define MAP_LM_CORNER90    4U   /* 直角 / 急弯：外侧 2~3 路 */
/* 丢线：不放弃，由地图接管；先降速，超过 1m 推算里程才停。
 * 用户要求："即使跑偏了、偏了很长距离（除非确实大于 1m）也不要触发保护不跑"。 */
#define MAP_LOST_SLOW_MS  250U
#define MAP_LOST_FADE_MS  400U
#define MAP_LOST_FLOOR    0.55f
#define MAP_LOST_GIVEUP_MM 1000.0f
#define MAP_RECOVER_MS    900U    /* 找回线后的"航向优先"窗口，同光电模式 */

#include <stddef.h>
#include "mode3_historical_map.h"
#include "track_path.h"        /* 正式赛道：完整一圈 + 两个环岛 */
#include "track_path_small.h"   /* 80x120 小矩形调试图，TRACK 1 切换 */

/* 地标个数直接由生成的地标表决定，加一个地标只要重跑生成脚本 */
#define MAP_LM_COUNT ((uint16_t)(sizeof(kFullLm) / sizeof(kFullLm[0])))
/* 环岛相切点（黑带与平滑线贴合处）的个数，同样由生成表决定 */
#define MAP_CP_COUNT ((uint16_t)(sizeof(kFullCp) / sizeof(kFullCp[0])))

typedef struct {
    const char *name;
    const int16_t (*pts)[2];
    uint16_t n;
} MapLoop;

static const MapLoop kLoops[] = {
    /* 完整一圈 = 主环 + 右环岛(J2 进出) + 左环岛(J1 进出)。
     * 单条主环不包含环岛，纯地图模式不会自己拐进去，所以用拼好的这条。
     * 2026-11-27：单条环岛路径（kLeft/kRight）已按 Flash 预算删除，
     * 现在只剩 kFull。上位机发 TRACK 1/2 会回 ERR。 */
    { "full",  kFull,  (uint16_t)(sizeof(kFull)  / sizeof(kFull[0]))  },
};
#define MAP_LOOP_COUNT (sizeof(kLoops) / sizeof(kLoops[0]))

/* 小图：只有一条环线，用于隔离预建图循迹的变量（直线 + 90 度直角） */
static const MapLoop kLoopsSmall[] = {
    { "small", SmallFull, (uint16_t)(sizeof(SmallFull) / sizeof(SmallFull[0])) },
};
#define MAP_LOOP_SMALL_COUNT (sizeof(kLoopsSmall) / sizeof(kLoopsSmall[0]))
static uint8_t s_track_sel;   /* 0 = 正式赛道（默认），1 = 小图 */

/* 手工下发的路径缓冲（MAPP）。为空时使用内置环线。 */
static int16_t  s_pts[MAP_MAX_PTS][2];
static uint16_t s_n;

/* 当前实际使用的路径：指向手工缓冲或内置环线 */
static const int16_t (*s_path)[2];
static uint8_t  s_rev;                 /* 1 = 逆着点序走（由车头朝向决定） */
static uint8_t  s_run;                 /* 1 = 已发车（MODE 只选来源，START 才走） */
static uint8_t  s_wp_ok;               /* 1 = s_st.wp 是可以当搜索窗口中心的段号 */
static uint8_t  s_pose_ok;             /* 1 = 收到过 MPOS（位姿是外部指定的，不是开机默认的 0,0） */
static uint8_t  s_closed;              /* 1 = 路径首尾重合（闭环），可以绕回起点继续走 */
static uint16_t s_start_seg;           /* 发车时所在的段号，闭环靠它判"跑完一圈" */
static uint8_t  s_armed;               /* 1 = 发车后已经离开过起点段（避免一起步就判终点） */
static uint16_t s_path_n;
static MapStatus s_st;
static uint32_t s_last_ms;
static float    s_kappa_f;
static float    s_speed_out;
static uint32_t s_run_ms;              /* 发车时刻，用于速度斜坡 */

static float    s_path_len;            /* 当前路径总长（mm），圈末校准用 */
static float    s_lap_odo;             /* 本次发车以来的推算里程（校准用） */

/* ---- 混合模式运行状态 ---- */
static float    s_ds_mm;               /* 本拍推算位移，丢线计时要用 */
static uint8_t  s_photo_ok;            /* 1 = 这一拍光电给了可信的线位置 */
static uint16_t s_lost_ms;             /* 连续丢线时间 */
static float    s_lost_mm;             /* 丢线以来推算走过多少毫米 */
static uint16_t s_rec_ms;              /* 找回线后的"航向优先"剩余时间 */
static float    s_pos_prev;            /* 上一拍的光电偏差（D 项用） */

/* ---- 地标对齐 ---- */
static uint8_t  s_lm_kind;             /* 上一拍检测到的地标类型（判上升沿用） */
static uint8_t  s_lm_cnt;              /* 同一特征连续出现的拍数（去抖） */
static uint8_t  s_lm_pending;          /* 1 = 本拍有一个地标待对齐 */
static uint8_t  s_lm_pending_kind;     /* 待对齐的地标类型 */
static float    s_lm_fix;              /* 上一次地标修正量 mm（诊断） */
static uint8_t  s_lm_last_kind;        /* 上一次真正对齐的地标类型（诊断） */
static uint8_t  s_lm_armed;            /* 1 = 上一段直道确实在正中的线上跑稳过 */
static uint16_t s_lm_arm_ms;           /* 直道居中累计时间 ms */
static uint8_t  s_seeing;              /* 1 = 本拍光电真的看到线（未经探头间隙保持） */
static uint8_t  s_cp_win;              /* 1 = 位姿在某个环岛相切点的窗口内 */
static uint8_t  s_cp_idx;              /* 命中的相切点下标 + 1（0 = 没命中） */
static uint8_t  s_assist;              /* 1 = 当前在用户指定的光电辅助区里 */
/* 连续"真全白"的时长（ms），弯道里也照常累加。
 * 不能用 s_lost_ms / s_lost_mm —— 那两个在弯道/拉直段里是冻结的
 * （故意不累计，否则 1m 连续弯会被判停车），拿来做纠偏力度只会恒为 0。 */
static uint16_t s_blind_ms;
static float    s_cp_fix;              /* 相切点这一拍补了多少（诊断） */
/* ---- 丢线搜索（照抄 line_track.c 的 s_search_dir / s_search_flip）---- */
static int8_t   s_search_dir;           /* 0 = 没在搜索；+1 往右 / -1 往左 */
static uint8_t  s_search_flip;          /* 1 = 本次搜索已经翻过一次方向 */
static uint8_t  s_search_lock;          /* 1 = 本次搜索超时过，看到线之前不再找 */
static float    s_search_hd;            /* 进入搜索那一刻的推算航向（°） */
static float    s_search_deg;           /* 本次搜索的翻向阈值（°） */
static uint16_t s_search_ms;            /* 本次搜索已经持续多少 ms */
static uint8_t  s_photo_ctrl;          /* 1 = 本拍不在弯道里，光电可以参与控制 */
static uint8_t  s_photo_ctrl_prev;
static uint8_t  s_dskip;                /* 1 = 这一拍跳过光电 D 项 */
static uint8_t  s_seg_open;             /* 1 = 当前在"拉直的开环段"上 */
static uint8_t  s_seg_corner;           /* 1 = 当前在弯道分区里（纯预建图开环） */
static int16_t  s_pos_hold;             /* 最近一次有效质心（间隙期间保持） */
static uint16_t s_gap_ms;               /* 还剩多少毫秒按"探头间隙"处理 */
/* ---- 伪丢线（见 MAP_FALSE_LOST_WIN_MS 的注释）---- */
static uint8_t  s_pos_valid;            /* 1 = 上电后已经真正看到过线 */
static float    s_pos_rate;             /* pos 每拍变化量（低通），全白时外推用 */
static uint16_t s_false_ms;             /* 本次伪丢线持续了多少 ms */
static uint8_t  s_false_lost;           /* 1 = 本拍是"带子在两个探头之间" */
static int16_t  s_pos_ctrl;             /* 本拍控制用的 pos（伪丢线时是外推值） */
static float    s_pos_ext;              /* 光电饱和时累积的横向扩展量 mm（见 MAP_POS_SAT） */

/* ---- 拉直段"扫视趋势反转点"检测（M05 / M11 / M23，2026-11-26 用户要求）----
 *
 * 几何保证（**不依赖能不能看到 00100**）：
 *   逆时针：M05 光电侧别 左→右→左，M11 右→左→右，M23 左→右→左；顺时针全部取反。
 *
 * 数学：每次扫视里 pos 对【沿弦距离 t】近似线性  pos = a + b·t，
 *       两段相邻扫视的反转点 = 两条直线的交点
 *                  t* = (a2 − a1) / (b1 − b2)
 *       盲区里 pos 看不到也没关系 —— 外推求交，精度由斜率决定（实测几毫米）。
 *
 * 用途：t* 落在某个地标的预期 WP 附近（±MAP_SW_WIN 段）时，
 *       把位姿的【沿弦位置】拉到该地标、把【横向偏移】拉到该处黑带的横向位置。
 *       **不产生任何转向输出**，纯修状态估计。
 */
/* 反转点离地标多少 mm 以内才认。2026-11-27 从 ±6 段(±300mm) 收到 ±80mm：
 * 同一段里的锯齿顶点间距只有 166~215mm，±300mm 会把相邻顶点（M04/M06）
 * 也算成"命中 M05"，于是位姿被拉到早 180mm 的地方 —— 越修越错。
 * ±80mm 只覆盖目标顶点，且大于实测检测误差（M11 那次 +64mm）。 */
#define MAP_SW_WIN_MM     80.0f
#define MAP_SW_POS_MIN    25     /* |pos| ≥ 这个才算有效扫视样本 */
#define MAP_SW_BLIND_MS   80U    /* 连续这么久没有有效样本 = 本次扫视结束 */
#define MAP_SW_MIN_SPAN   6.0f   /* 一次扫视至少要覆盖这么多 mm 才算数 */
#define MAP_SW_B_MIN      0.05f  /* |b| 太小（几乎平行）不参与求交 */

typedef struct {
    uint16_t wp;      /* 地标所在段号（正序） */
    int8_t   dir;     /* 逆时针时第一段扫视的 pos 方向：+1 升 / -1 降 */
} MapSweepLm;

static const MapSweepLm kSweepLm[] = {
    {  49U, (int8_t) 1 },   /* M05：左→右→左 */
    {  83U, (int8_t)-1 },   /* M11：右→左→右 */
    { 152U, (int8_t) 1 },   /* M23：左→右→左 */
};
#define MAP_SW_LM_N (sizeof(kSweepLm) / sizeof(kSweepLm[0]))

static float    s_sw_t0;      /* 本次扫视第一个有效样本 */
static float    s_sw_p0;
static float    s_sw_t1;      /* 本次扫视最后一个有效样本 */
static float    s_sw_p1;
static uint8_t  s_sw_have;    /* 本次扫视是否已有样本 */
static int8_t   s_sw_dir;     /* 本次扫视内部 pos 的变化方向 +1/-1（0 = 还没定） */
static float    s_sw_a;       /* 上一次扫视的拟合直线 a */
static float    s_sw_b;       /* 上一次扫视的拟合直线 b */
static uint8_t  s_sw_prev;    /* 上一次扫视是否有效 */
static uint8_t  s_sw_last_rev;/* 上一次反转落在哪条地标上（防止同一段反复修） */
/* ---- 纠偏动作锁存（2026-11-25 用户要求）----
 * "在闭环段发出的纠偏动作，必须完全执行完才归还地图；即使车头已经开进
 *  开环区间，也要把这个动作做完。" 以前是每拍按当前区段重新判断，
 * 一离开触发区就归零 —— 用户看到的"过了这一点就不做了"。 */
static uint8_t  s_cp_latch;             /* 1 = 有一个纠偏动作正在做（不看区段） */
static uint16_t s_cp_latch_ms;          /* 这个动作已经做了多久 */
static float    s_head;                 /* 车头朝向积分（照搬 line_track.c） */
static float    s_yaw_f;                /* 偏航角速度低通（只给航向积分用） */
static uint16_t s_off_ms;               /* |pos| >= 75 的持续时间，判"真在弯里" */
static uint32_t s_center_hold_ms;
/* 每段的单位切向（×100 存 int8），按【行驶方向】算，与 map_pt 同序。
 * 只在选路径 / 改路径时构建一次，Map_Step 里只做乘加，开销可忽略。 */
static int8_t   s_tx[MAP_TAN_MAX];
static int8_t   s_ty[MAP_TAN_MAX];
#define MAP_START_RAMP_MS 600U        /* 发车后 600ms 内把目标速度从 0 拉到设定值 */

/* 位姿（单位 mm / 度），航向逆时针为正 */
static float s_x;
static float s_y;
static float s_hd;
static float s_odo;
static float s_cnt;      /* 原始计数累计（两轮平均），标定用 */

static float clampf(float v, float lo, float hi)
{
    if (v > hi) {
        return hi;
    }
    if (v < lo) {
        return lo;
    }
    return v;
}

/* 牛顿迭代开方，避免引入 libm 的 sqrtf。 */
static float sqrt_f(float x)
{
    float r;
    uint8_t k;
    if (x <= 0.0f) {
        return 0.0f;
    }
    r = (x > 1.0f) ? x : 1.0f;
    for (k = 0U; k < 16U; ++k) {
        r = 0.5f * (r + (x / r));
    }
    return r;
}

/* 按"实际行驶方向"取第 i 个路径点：s_rev=1 时把点序倒过来用。 */
static const int16_t *map_pt(uint16_t i)
{
    return s_rev != 0U ? s_path[s_path_n - 1U - i] : s_path[i];
}

static uint8_t segmented_mode(void) { return s_st.mode == MAP_SEGMENTED; }
static uint8_t map_hybrid(void) { return s_st.mode == MAP_HYBRID || segmented_mode(); }

/* These profiles share the same float prefix without changing the settings layout. */
static const uint8_t *s_map_tuning = ((const uint8_t *)&g_params + offsetof(AppParams, map_cpm));
#define MAP_OFFSET(key) offsetof(Mode3Params, key)
static float map_param(uint16_t offset)
{
    float value;
    memcpy(&value, s_map_tuning + offset, sizeof(value));
    return value;
}
_Static_assert(offsetof(AppParams, map_cpm) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_CPM), "map tuning order");
_Static_assert(offsetof(AppParams, map_oscale) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_OSCALE), "map tuning order");
_Static_assert(offsetof(AppParams, map_track_mm) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_TRACK), "map tuning order");
_Static_assert(offsetof(AppParams, map_ld_mm) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_LD), "map tuning order");
_Static_assert(offsetof(AppParams, map_kff) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_KFF), "map tuning order");
_Static_assert(offsetof(AppParams, map_alat) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_ALAT), "map tuning order");
_Static_assert(offsetof(AppParams, map_speed_min) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_MIN), "map tuning order");
_Static_assert(offsetof(AppParams, map_kyaw) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_KYAW), "map tuning order");
_Static_assert(offsetof(AppParams, map_kpos) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_KPOS), "map tuning order");
_Static_assert(offsetof(AppParams, map_kpos_d) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_KPD), "map tuning order");
_Static_assert(offsetof(AppParams, map_cspd) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_CSPD), "map tuning order");
_Static_assert(offsetof(AppParams, map_cpk) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_CPK), "map tuning order");
_Static_assert(offsetof(AppParams, map_kpose) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_KPOSE), "map tuning order");
_Static_assert(offsetof(AppParams, map_speed) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_SPEED), "map tuning order");
_Static_assert(offsetof(AppParams, map_khd) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_KHD), "map tuning order");
_Static_assert(offsetof(AppParams, map_dif) - offsetof(AppParams, map_cpm) == MAP_OFFSET(H3_DIF), "map tuning order");


static float map_cpm(void)
{
    float cpm = map_param(MAP_OFFSET(H3_CPM));
    return cpm > 0.0f ? cpm : 10.0f;
}

/* 扫描第 k 段，更新"离车最近的线段"。k 最大为 s_path_n-2（末段合法）。 */
static void map_scan_seg(uint16_t k, float *best, uint16_t *seg, float *seg_t)
{
    const int16_t *pk = map_pt(k);
    const int16_t *pk1 = map_pt((uint16_t)(k + 1U));
    float ax = (float)pk[0];
    float ay = (float)pk[1];
    float ex = (float)pk1[0] - ax;
    float ey = (float)pk1[1] - ay;
    float tx = s_x - ax;
    float ty = s_y - ay;
    float den = (ex * ex) + (ey * ey);
    float t = (den > 1.0f) ? (((tx * ex) + (ty * ey)) / den) : 0.0f;
    float qx;
    float qy;
    float d2;

    if (t < 0.0f) {
        t = 0.0f;
    } else if (t > 1.0f) {
        t = 1.0f;
    }
    qx = tx - (t * ex);
    qy = ty - (t * ey);
    d2 = (qx * qx) + (qy * qy);
    if (d2 < *best) {
        *best = d2;
        *seg = k;
        *seg_t = t;
    }
}

/* 路径首尾重合 = 闭环（内置的大图和小图都是）。
 * 闭环必须能"绕回第一个点"，否则车一过发车线：
 *   ① 前视点没地方可指，DS 从 Ld² 掉到几十毫米，转向瞬间失控；
 *   ② 只能靠"到达最后一个点"判定跑完 —— 那样只有正好从发车线起步才算一圈。
 * 2026-11-24 实车就是这么误停的：从第 268 段起步，跑 3640mm 就判了终点。 */
static void map_update_closed(void)
{
    s_closed = 0U;
    if ((s_path != 0) && (s_path_n >= 3U)) {
        const int16_t *a = map_pt(0);
        const int16_t *b = map_pt((uint16_t)(s_path_n - 1U));
        float dx = (float)b[0] - (float)a[0];
        float dy = (float)b[1] - (float)a[1];
        s_closed = (((dx * dx) + (dy * dy)) < 100.0f) ? 1U : 0U;   /* 10mm 以内算重合 */
    }
}

/* 从路径上的 (seg, seg_t) 沿行驶方向前进 dist 毫米，输出该点坐标。
 * 闭环会绕回第一个点继续走；开链走到头就停在末点。
 * dist=0 就是取当前点（用于纯跟踪的前视点）。 */
static void map_walk_fwd(uint16_t seg, float seg_t, float dist, float *ox, float *oy)
{
    float cx;
    float cy;
    float remain = dist;
    uint16_t i = seg;
    {
        const int16_t *pa = map_pt(seg);
        const int16_t *pb = map_pt((uint16_t)(seg + 1U));
        cx = (float)pa[0] + (seg_t * ((float)pb[0] - (float)pa[0]));
        cy = (float)pa[1] + (seg_t * ((float)pb[1] - (float)pa[1]));
    }
    /* 迭代次数用 s_path_n 封顶：闭环下 dist 若大于整圈长度，没这个上限会死循环。 */
    for (uint16_t guard = 0U; guard <= s_path_n; ++guard) {
        uint16_t nxt = (uint16_t)(i + 1U);
        const int16_t *pn;
        float nx;
        float ny;
        float sl;

        if (nxt >= s_path_n) {
            if (s_closed == 0U) {
                break;
            }
            nxt = 0U;
        }
        pn = map_pt(nxt);
        nx = (float)pn[0];
        ny = (float)pn[1];
        sl = sqrt_f(((nx - cx) * (nx - cx)) + ((ny - cy) * (ny - cy)));
        if (sl <= 0.5f) {
            i = nxt;
            continue;
        }
        if (remain <= sl) {
            float f = remain / sl;
            cx += f * (nx - cx);
            cy += f * (ny - cy);
            break;
        }
        remain -= sl;
        cx = nx;
        cy = ny;
        i = nxt;
    }
    *ox = cx;
    *oy = cy;
}

/* 路径在"车前方约 MAP_CURV_WIN 处"的几何曲率（1/mm）。
 *
 * 这是【路径本身】的曲率，和车偏了多少无关：直道接近 0，直角/环岛很大。
 * 取当前最近点、再往前 W、再往前 2W 三点做外接圆，等效于以车前方 W 处为中心、
 * 用 ±W 的窗口做局部拟合 —— 既有平滑效果（不追逐点锯齿），又自带 W 的提前量，
 * 使减速发生在进弯之前而不是弯里。
 *
 * 为什么不能用控制曲率 κ（左偏量/Ld²）来限速：车只要偏出 ~Ld²·κmax/2 = 90mm
 * 它就饱和，而实车几乎一直偏着 —— 于是 R 恒为 180mm、减速系数恒为地板 0.70，
 * SP 全程钉在 4.2。2026-11-24 日志 2026-11-24-191902 实测就是这样。 */
static float map_path_kappa(uint16_t seg, float seg_t)
{
    const int16_t *p0 = map_pt(seg);
    float ax;
    float ay;
    float bx;
    float by;
    float oax = (float)p0[0];
    float oay = (float)p0[1];
    float la;
    float lb;
    float lc;
    float area2;      /* 2 × 三角形面积（叉积） */

    map_walk_fwd(seg, seg_t, MAP_CURV_WIN, &ax, &ay);
    map_walk_fwd(seg, seg_t, MAP_CURV_WIN * 2.0f, &bx, &by);

    la = sqrt_f(((ax - oax) * (ax - oax)) + ((ay - oay) * (ay - oay)));
    lb = sqrt_f(((bx - ax) * (bx - ax)) + ((by - ay) * (by - ay)));
    lc = sqrt_f(((bx - oax) * (bx - oax)) + ((by - oay) * (by - oay)));
    if ((la < 1.0f) || (lb < 1.0f) || (lc < 1.0f)) {
        return 0.0f;
    }
    /* 共线（直道）时叉积≈0，直接返回 0，免得除出一个巨大的 κ。
     * 叉积的符号就是转向方向：map_walk_fwd 是沿行驶方向走的，
     * 叉积 > 0 = 左转（逆时针，ω > 0），与位姿的航向约定一致。
     * 混合模式的前馈要拿它当有符号曲率用（限速那边取绝对值）。 */
    area2 = ((ax - oax) * (by - oay)) - ((ay - oay) * (bx - oax));
    if (area2 < 0.0f) {
        if (area2 > -1.0f) {
            return 0.0f;
        }
        /* 外接圆半径 R = a·b·c / (2·面积) = a·b·c / area2，于是 κ = area2/(a·b·c) */
        return area2 / (la * lb * lc);
    }
    if (area2 < 1.0f) {
        return 0.0f;
    }
    return area2 / (la * lb * lc);
}

/* 闭环上两个段号之间的最短距离（段数）。开链时就是普通差值。 */
static uint16_t map_seg_dist(uint16_t a, uint16_t b)
{
    uint16_t d = (a > b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
    if ((s_closed != 0U) && (s_path_n >= 3U)) {
        uint16_t ring = (uint16_t)(s_path_n - 1U);
        uint16_t e = (uint16_t)(ring - d);
        if (e < d) {
            d = e;
        }
    }
    return d;
}

/* 建"每段单位切向"表。必须在 s_path / s_path_n / s_rev 都定好之后调用。
 * 单位向量 ×100 存进 int8（分辨率 1%，够用来比较方向）。 */
static void map_build_tangents(void)
{
    uint16_t n = (s_path_n >= 2U) ? (uint16_t)(s_path_n - 1U) : 0U;

    if (n > MAP_TAN_MAX) {
        n = MAP_TAN_MAX;
    }
    s_path_len = 0.0f;
    for (uint16_t i = 0U; i < n; ++i) {
        const int16_t *a = map_pt(i);
        const int16_t *b = map_pt((uint16_t)(i + 1U));
        float dx = (float)b[0] - (float)a[0];
        float dy = (float)b[1] - (float)a[1];
        float len = sqrt_f((dx * dx) + (dy * dy));

        s_path_len += len;
        if (len < 0.5f) {
            /* 重合点：沿用上一段方向，免得留下一个 (0,0) 的"无方向"段 */
            if (i > 0U) {
                s_tx[i] = s_tx[i - 1U];
                s_ty[i] = s_ty[i - 1U];
            } else {
                s_tx[i] = 100;
                s_ty[i] = 0;
            }
        } else {
            s_tx[i] = (int8_t)((dx / len) * 100.0f);
            s_ty[i] = (int8_t)((dy / len) * 100.0f);
        }
    }
}

/* 回正种子：车头相对【路径切向】的朝向误差（度，逆时针为正）。
 *
 * cross = tx·sin(hd) − ty·cos(hd) ≈ sin(车头 − 路径方向)
 * 小角度下乘 57.29578 就是度。符号与 s_head 的约定天然一致：
 *   车头偏左(cross>0) → 种子>0 → M_KHD×种子 > 0 → 右打，正好回正。
 *
 * 为什么混合模式要算这个：光电模式的 s_head 是"追线期间攒下的转角"积分，
 * 而混合模式真丢线时 s_head 被清零（丢线期间车是按地图走的）。
 * 结果就是用户看到的"回到 00100 却没有回转"：
 *   位置项在 |pos|<死区时恒为 0、D 项被 s_rec_ms 关掉 900ms、
 *   航向项又被清零 —— 那一刻能用的出力是 0。
 * 混合模式有光电模式没有的东西：路径。这个误差可以直接量出来，不积分、不漂。 */
static float map_rebound_seed(void)
{
    float tx;
    float ty;
    float cross;
    float seed;
    uint16_t seg = s_st.wp;

    if ((s_path == 0) || (seg >= s_path_n) || (seg >= MAP_TAN_MAX)) {
        return 0.0f;                     /* 没有路径：退回原来的"清零"行为 */
    }
    tx = (float)s_tx[seg] * 0.01f;
    ty = (float)s_ty[seg] * 0.01f;
    if ((tx == 0.0f) && (ty == 0.0f)) {
        return 0.0f;                     /* 用户路径没建切向表：不猜 */
    }
    cross = (tx * sin_deg(s_hd)) - (ty * cos_deg(s_hd));
    seed = cross * 57.29578f;
    /* 封顶 40°（用户 2026-11-25 指定）：位姿漂了也不至于甩一下。
     * 40° × M_KHD(0.15) ≈ 6 counts，约差速限幅的一半。 */
    if (seed > MAP_REBOUND_MAX_DEG) {
        seed = MAP_REBOUND_MAX_DEG;
    } else if (seed < -MAP_REBOUND_MAX_DEG) {
        seed = -MAP_REBOUND_MAX_DEG;
    }
    return seed;
}

/* 跑完一圈时用「地图路径长 / 本圈推算里程」反推真实打滑比例，直接修正 M_OSCALE。
 *
 * 为什么只能在这里做：车上没有任何传感器能直接测地面走了多远。
 * 编码器数的是轮子转了多少，而轮子转多少 / 车走多远 = 打滑比，随地面、胎况、
 * 速度变化（实测同一套参数下 1.02~1.42）。唯一能观测到它的事件就是
 * 「回到起点」—— 那一刻真实里程恒等于路径长度。
 *
 * 注意：位姿误差是绕发车点按比例的相似变换，所以回到起点这个事件本身是准的
 * （起点缩放后还是起点），用它对里程做比例校准在数学上是成立的。
 * 跑完一圈后 M_OSCALE 立刻生效，下一次发车就按新值走；落盘交给
 * Settings_Poll（退出平衡时写 Flash，避免在平衡中擦写 30~50ms 影响控制）。 */
static void map_lap_calibrate(void)
{
    float ratio;
    float next;

    if ((s_closed == 0U) || (s_path_len < 200.0f) || (s_lap_odo < 200.0f)) {
        return;
    }
    ratio = s_path_len / s_lap_odo;
    /* 只接受 ±30% 以内的修正。超出就不是"打滑变了"，而是位姿/里程已经乱了，
     * 这时候硬改只会把下一次跑得更糟，宁可不动。 */
    if ((ratio < 0.70f) || (ratio > 1.30f)) {
        return;
    }
    next = map_param(MAP_OFFSET(H3_OSCALE)) * ratio;
    if (next < 0.10f) {
        next = 0.10f;
    }
    if (next > 1.50f) {
        next = 1.50f;
    }
    g_params.map_oscale = next;
    s_st.calib = ratio;
}

/* 车头方向与第 k 段切向的夹角余弦：1 = 完全平行，-1 = 反向。
 * s_tx/s_ty 里存的是 ×100 的整数，这里乘回 0.01。 */
static float map_dir_dot(uint16_t k, float c, float sn)
{
    return ((c * (float)s_tx[k]) + (sn * (float)s_ty[k])) * 0.01f;
}

/* 这一段是不是"拉直的开环段"（kFullOpen，由 round_corners.py 生成）。
 *
 * 2026-11-25：M03~M07 / M09~M14 / M20~M25 是连续 120° 折返，本车实际最小
 * 转弯半径约 300mm，压不住线、一进就丢线。用户决定这几段把路径拉直、开环
 * 冲过去。既然是直着穿过折返的黑带，中途会横穿好几道线 —— 这时候让光电
 * 参与转向反而会把车拧出去，所以这几段（以及紧随其后的几段过渡）强制关掉
 * 光电与地标检测，纯靠预建图。 */
/* 分区位掩码（kFullBits，由 round_corners.py 生成）：
 *   bit0 = 拉直的开环段   bit1 = 弯道   bit2 = 光电辅助区
 * 原来是三张独立的 0/1 表（3×341 字节），合成一张省 682 字节 Flash。
 * 一次读表 + 一次位与，72MHz 无 FPU 下同样不花时间。 */
#define MAP_ZB_OPEN   0x01U
#define MAP_ZB_CORNER 0x02U
#define MAP_ZB_ASSIST 0x04U

/* 段号 → 离线表的数组下标（2026-11-25 修）。
 *
 * ⚠ 老问题：顺时针跑（s_rev=1）时，`s_st.wp` 和 map_pt(i) 用的都是
 * 【倒序空间】的下标（map_pt(i) = s_path[s_path_n-1-i]），但 kFullBits /
 * kFullOpenFix / kFullCp 这些离线表是按【点序（正序）】下标存的。
 * 直接把倒序下标当数组下标去查 → 查到的是赛道上镜像位置的另一个点：
 * 直线被当成弯道、弯道被当成直线、辅助区和相切点全错位。
 * 以前一直只跑逆时针（SRV=0）所以没暴露。
 * 这里统一换算成【正序下标】再查表。 */
static uint16_t map_tbl_idx(uint16_t seg)
{
    if ((s_rev != 0U) && (seg < s_path_n) && (s_path_n > 0U)) {
        return (uint16_t)(s_path_n - 1U - seg);
    }
    return seg;
}

static uint16_t mode3_boundary_seg(uint8_t optical_exit)
{
    uint16_t forward = (s_rev ^ optical_exit) ? MODE3_M27_M28_MID_WP : MODE3_M02_M01_QUARTER_WP;
    /* The reverse segment starts at the forward segment's far endpoint. */
    return s_rev ? (uint16_t)(s_path_n - 2U - forward) : forward;
}

static uint8_t map_seg_bits(uint16_t seg)
{
    if (s_path != kFull || seg >= s_path_n - 1U) return 0U;
    const uint16_t *runs = segmented_mode() ? kMode3Bits : kFullBits;
    uint16_t index = map_tbl_idx(seg);
    while (index >= (*runs >> 3U)) ++runs;
    return (uint8_t)(*runs & 7U);
}

static uint8_t map_seg_open(uint16_t seg)
{
    return ((map_seg_bits(seg) & MAP_ZB_OPEN) != 0U) ? 1U : 0U;
}

/* 这一段是不是【弯道】（kFullZone，由 round_corners.py 按路径曲率离线生成）。
 *
 * 2026-11-25 用户定下的总原则：**所有弯道纯预建图开环，只有直道让光电闭环**。
 * 理由是本车的物理安装：光电板在小车正下方，不像别的车那样用横杠伸到车头。
 * 等板子压到弯道上时，车头早就该转过去了 —— 弯道里任何光电修正都是滞后的，
 * 只会把车往弯外推。
 *
 * 为什么用查表而不是在线比曲率阈值（原来 MAP_PHOTO_KAPPA_GATE 的做法）：
 *   ① 在线判弯用的是【前视 150mm】的曲率，进弯前就关、出弯后才开，
 *      边界随位姿抖动，光电会一会儿开一会儿关；
 *   ② 平滑后的路径曲率在 0.0000~0.0021 之间连续分布，没有一个天然的分界
 *      让阈值稳得住 —— 实测门限 0.0025 时 L 环（峰值 0.00206）整个没关掉；
 *   ③ 预建图本来就知道每一段的形状，没道理让固件去猜。
 * 查表还有个好处：每拍只是一次数组索引，72MHz 无 FPU 下不花时间。 */
static uint8_t map_seg_corner(uint16_t seg)
{
    return ((map_seg_bits(seg) & MAP_ZB_CORNER) != 0U) ? 1U : 0U;
}

/* 这一段是不是【光电辅助区】（kFullAssist，2026-11-25 用户逐段指定）。
 * 这些区段看着像直线，但曲率仍在门限之上被判成开环，光电本来是关着的。
 * 用户要求：这些段里光电要参与 —— 看得到线就按偏差成比例修正，
 * 全白就按上下文找线。其余路段保持纯预建图开环。 */
static uint8_t map_seg_assist(uint16_t seg)
{
    return ((map_seg_bits(seg) & MAP_ZB_ASSIST) != 0U) ? 1U : 0U;
}

/* 拉直段"按折线侧全白纠偏"已于 2026-11-26 停用，kFullOpenFix 表也不再导出
 * （省 341 字节 Flash）。需要恢复时：把生成器里 emit 的 `if False` 放开，
 * 再把 build_open_fix 的调用放开，然后把这里换回查表实现。 */

/* 收掉当前扫视段：拟合成直线，和上一段求交点。
 * 返回 1 = 算出一次反转点（*out_t 有效）。 */
static uint8_t map_sweep_close(float *out_t)
{
    float span = s_sw_t1 - s_sw_t0;
    uint8_t hit = 0U;

    if (span >= MAP_SW_MIN_SPAN) {
        float b = (s_sw_p1 - s_sw_p0) / span;

        if ((b > MAP_SW_B_MIN) || (b < -MAP_SW_B_MIN)) {
            float a = s_sw_p0 - (b * s_sw_t0);

            if ((s_sw_prev != 0U) && ((b * s_sw_b) < 0.0f)) {
                *out_t = (a - s_sw_a) / (s_sw_b - b);
                hit = 1U;
            }
            s_sw_a = a;
            s_sw_b = b;
            s_sw_prev = 1U;
        }
    }
    return hit;
}

/* 拉直段扫视检测：每拍喂一次 (pos, 沿路径绝对距离 t_mm)。
 * 返回 1 = 本拍算出一个锯齿顶点（*out_t 给出它的 t），调用方再按地标匹配。
 *
 * 2026-11-27 关键修正：**扫视方向一变就当场切段**。
 * 原来只靠"盲区 ≥80ms"切段，而实测 WP=48 那帧 `BL=0`（带子连续可见地
 * 从左侧扫到右侧），两段被并成一段 → 首末样本几乎相同 → 斜率 ≈0 → 判无效
 * → 永远等不到"第二段"，M05 一次都没触发。 */
static uint8_t map_sweep_step(int16_t pos, float t_mm, uint8_t blind_ms, float *out_t)
{
    if ((pos >= MAP_SW_POS_MIN) || (pos <= -MAP_SW_POS_MIN)) {
        if (s_sw_have == 0U) {
            s_sw_t0 = t_mm;
            s_sw_p0 = (float)pos;
            s_sw_t1 = t_mm;
            s_sw_p1 = (float)pos;
            s_sw_dir = 0;
            s_sw_have = 1U;
            return 0U;
        }
        {
            float dp = (float)pos - s_sw_p1;
            int8_t ds = (dp > 0.5f) ? (int8_t)1 : ((dp < -0.5f) ? (int8_t)-1 : (int8_t)0);
            uint8_t hit = 0U;

            if ((ds != 0) && (s_sw_dir != 0) && (ds != s_sw_dir)) {
                /* 趋势掉头 = 一个锯齿顶点：收掉上一段，新段从拐点续上 */
                hit = map_sweep_close(out_t);
                s_sw_t0 = s_sw_t1;
                s_sw_p0 = s_sw_p1;
            }
            if (ds != 0) {
                s_sw_dir = ds;
            }
            s_sw_t1 = t_mm;
            s_sw_p1 = (float)pos;
            return hit;
        }
    }
    if ((s_sw_have != 0U) && (blind_ms >= MAP_SW_BLIND_MS)) {
        uint8_t hit = map_sweep_close(out_t);

        s_sw_have = 0U;
        return hit;
    }
    return 0U;
}

/* 位姿是不是落在某个环岛相切点的窗口里（前后各 MAP_CP_WIN 段）。 */
static uint8_t map_near_checkpoint(uint16_t seg)
{
    if (s_path != kFull) {
        return 0U;
    }
    const uint16_t n = segmented_mode() ? sizeof(kMode3Cp) / sizeof(kMode3Cp[0]) : MAP_CP_COUNT;
    for (uint16_t i = 0U; i < n; ++i) {
        /* 相切点表里存的是【正序】段号，seg 在顺时针跑时是倒序下标，先换算 */
        int32_t ds = (int32_t)map_tbl_idx(seg) - (int32_t)(segmented_mode() ? kMode3Cp[i] : kFullCp[i][2]);

        if (s_closed != 0U) {
            int32_t ring = (int32_t)s_path_n - 1;
            ds = ((ds % ring) + ring) % ring;
            if (ds > (ring / 2)) {
                ds -= ring;
            }
        }
        if ((ds >= -(int32_t)MAP_CP_WIN) && (ds <= (int32_t)MAP_CP_WIN)) {
            return (uint8_t)(i + 1U);   /* 返回 1 基下标，0 = 不在任何窗口里 */
        }
    }
    return 0U;
}

/* 找路径上离当前位姿最近的点。窗口优先（±MAP_SEARCH_WIN 段），
 * 窗口内结果不可信时才全局兜底。输出段号、段内插值参数、插值坐标。 */
static void map_find_nearest(uint16_t *seg_out, float *t_out,
                             float *cx_out, float *cy_out)
{
    uint16_t seg = 0U;
    float seg_t = 0.0f;
    float best = 1e18f;
    uint16_t lastseg = (uint16_t)(s_path_n - 2U);
    uint16_t ring = (uint16_t)(lastseg + 1U);

    if ((s_wp_ok != 0U) && (s_st.wp <= lastseg)) {
        int16_t base = (int16_t)s_st.wp;

        for (int16_t d = -(int16_t)MAP_SEARCH_WIN;
             d <= (int16_t)MAP_SEARCH_WIN; ++d) {
            int16_t kk = (int16_t)(base + d);
            if (s_closed == 0U) {
                if ((kk < 0) || (kk > (int16_t)lastseg)) {
                    continue;
                }
                map_scan_seg((uint16_t)kk, &best, &seg, &seg_t);
            } else {
                int32_t k2 = (((int32_t)kk % (int32_t)ring) + (int32_t)ring)
                             % (int32_t)ring;
                map_scan_seg((uint16_t)k2, &best, &seg, &seg_t);
            }
        }
    }

    if (best > (MAP_SEARCH_FAR * MAP_SEARCH_FAR)) {
        /* 全局兜底。只认"车头大致朝向"的段（±60°）：
         * 位姿沿路径漂几百毫米之后，纯按距离最近的段可能落在相邻另一条
         * 腿上（平行赛道间距只有 300~500mm）。一旦吸到错腿，车头与切向
         * 夹角 >75°，方向保护直接把车停死 —— 2026-11-24 21:37 那次
         * 就是 WP 从 129 一步跳到 149、BLK=1 停住。 */
        float c = cos_deg(s_hd);
        float sn = sin_deg(s_hd);
        uint8_t found = 0U;

        best = 1e18f;
        seg = 0U;
        seg_t = 0.0f;
        for (uint16_t k = 0U; k <= lastseg; ++k) {
            float dot = map_dir_dot(k, c, sn);
            if (dot < 0.5f) {
                continue;
            }
            map_scan_seg(k, &best, &seg, &seg_t);
            found = 1U;
        }
        if (found == 0U) {
            /* 车头与整条路径都不平行（刚摆好位、朝向还没对上）：退回纯距离 */
            best = 1e18f;
            for (uint16_t k = 0U; k <= lastseg; ++k) {
                map_scan_seg(k, &best, &seg, &seg_t);
            }
        }
    }

    s_st.wp = seg;
    s_wp_ok = 1U;

    {
        const int16_t *pa = map_pt(seg);
        const int16_t *pb = map_pt((uint16_t)(seg + 1U));

        *cx_out = (float)pa[0] + (seg_t * ((float)pb[0] - (float)pa[0]));
        *cy_out = (float)pa[1] + (seg_t * ((float)pb[1] - (float)pa[1]));
    }
    *seg_out = seg;
    *t_out = seg_t;
}

/* 位图 → 地标类型。0 = 没有，1 = 十字/宽线，2 = Y 口。
 * 判据与 line_track 里那套（已实车验证过能正确进环）一致：
 *   十字：4~5 路同时压线（11110 / 11111 / 01111）
 *   Y 口：恰好 2 路压线且中间有洞 = 两段线；两个最外侧同时亮（0x11）不算。 */
/* 角点特征位图（bit0..bit4 对应一路..五路，1 = 压到黑线）。
 *
 * 直角 / 急弯：车是【斜着横切】黑带的，五路板一次能压到 2~3 路，
 *   而且一定压在最外侧那一路：
 *     11000 11100 01110 00111 00011
 * 120° 折返：两条腿几乎贴着，几乎原路返回，只压得到中间 1~2 路：
 *     01100 00110
 *
 * 为什么【没有】收 01000 / 00010（单路偏出）：正常循迹时线稍微偏一点就是
 * 这个位图，它是全车最常见的读数之一。角点在全赛道有 21 个、识别区 250mm，
 * 单路一帧就能把位姿拽过去 250mm —— 错的修正比不修正更糟。实测确实需要
 * 再放宽时，把这两个值加回 kMaskCorner120 即可，但一定要同时把
 * MAP_LM_GATE_CORNER_MM 收紧。 */
static const uint8_t kMaskCorner90[]  = { 0x03U, 0x07U, 0x0EU, 0x1CU, 0x18U };
static const uint8_t kMaskCorner120[] = { 0x06U, 0x0CU };
#define MAP_LM_MASK90_N  (sizeof(kMaskCorner90) / sizeof(kMaskCorner90[0]))
#define MAP_LM_MASK120_N (sizeof(kMaskCorner120) / sizeof(kMaskCorner120[0]))

static uint8_t map_landmark_kind(const PhotoState *photo)
{
    uint8_t m;
    uint8_t lo = 0xFFU;
    uint8_t hi = 0U;
    uint8_t cnt = 0U;

    if ((photo == 0) || (photo->lost != 0U)) {
        return 0U;
    }
    m = (uint8_t)(photo->mask & 0x1FU);
    for (uint8_t i = 0U; i < 5U; ++i) {
        if ((m & (uint8_t)(1U << i)) != 0U) {
            if (lo == 0xFFU) {
                lo = i;
            }
            hi = i;
            ++cnt;
        }
    }
    if (cnt >= 4U) {
        return MAP_LM_CROSS;      /* 4~5 路全压：十字 */
    }
    for (uint8_t i = 0U; i < MAP_LM_MASK90_N; ++i) {
        if (m == kMaskCorner90[i]) {
            return MAP_LM_CORNER90;
        }
    }
    for (uint8_t i = 0U; i < MAP_LM_MASK120_N; ++i) {
        if (m == kMaskCorner120[i]) {
            return MAP_LM_CORNER120;
        }
    }
    if ((cnt == 2U) && ((uint8_t)(hi - lo + 1U) > cnt) && (m != 0x11U)) {
        return MAP_LM_Y;          /* 两段线、中间有洞：Y 口 */
    }
    return 0U;
}

/* 用地标反过来校准地图位姿。
 *
 * 为什么这条能修"里程比例误差"：Y 口和十字是**离散的、位置已知的事件**。
 * 光电在哪一拍看到它，就等于在说"车此刻正好在这个坐标上"。
 * 如果地图以为车还在 J2 前面 300mm，那 300mm 就是里程算错的部分 ——
 * 直接把位姿平移到地标点（保持横向偏移），误差不跨路段累积。
 *
 * 这是整套系统里除了"回到起点"之外，第二个能观测到沿路径进度的机会。
 * 返回 1 = 位姿动过，调用方需要重新投影一次。 */
static uint8_t map_landmark_fix(uint8_t kind, uint16_t seg, float cx, float cy)
{
    uint16_t lastseg;
    int32_t ring;
    float best_d2 = 1e18f;
    uint16_t best_i = 0U;
    uint8_t found = 0U;

    if ((s_path == 0) || (s_path_n < 3U) || (kind == 0U)) {
        return 0U;
    }
    lastseg = (uint16_t)(s_path_n - 2U);
    ring = (int32_t)lastseg + 1;

    /* 先算"离当前路径点有多近"，超过门限直接不认 —— 这是防误触的第一道闸。 */
    const int16_t (*landmarks)[3] = segmented_mode() ? kMode3Lm : kFullLm;
    const uint16_t count = segmented_mode() ? sizeof(kMode3Lm) / sizeof(kMode3Lm[0]) : MAP_LM_COUNT;
    for (uint16_t li = 0U; li < count; ++li) {
        if ((uint8_t)landmarks[li][2] != kind) {
            continue;
        }
        /* 只在当前段号 ±MAP_LM_WIN_SEG 段内找：同一个交点在环岛进出各出现一次，
         * 不加这个窗口，可能吸到另一个口上。 */
        for (int16_t o = -(int16_t)MAP_LM_WIN_SEG;
             o <= (int16_t)MAP_LM_WIN_SEG; ++o) {
            int32_t k = (int32_t)seg + (int32_t)o;
            const int16_t *p;
            float dx;
            float dy;
            float d2;

            if (s_closed != 0U) {
                k = ((k % ring) + ring) % ring;
            } else if ((k < 0) || (k > (int32_t)lastseg)) {
                continue;
            }
            p = map_pt((uint16_t)k);
            dx = (float)p[0] - (float)landmarks[li][0];
            dy = (float)p[1] - (float)landmarks[li][1];
            d2 = (dx * dx) + (dy * dy);
            /* 地标坐标必须真的落在路径上（20mm 以内），否则是配置写错了 */
            if ((d2 < 400.0f) && (d2 < best_d2)) {
                best_d2 = d2;
                best_i = (uint16_t)k;
                found = 1U;
            }
        }
    }
    if (found == 0U) {
        return 0U;
    }

    {
        const int16_t *p = map_pt(best_i);
        float dx = (float)p[0] - cx;
        float dy = (float)p[1] - cy;
        float d2 = (dx * dx) + (dy * dy);
        /* 角点密度高（全赛道 21 个），门限收紧，免得相邻两个角点的识别区重叠 */
        float gate = (kind >= 3U) ? MAP_LM_GATE_CORNER_MM : MAP_LM_GATE_MM;

        if ((d2 < (MAP_LM_MIN_MM * MAP_LM_MIN_MM)) ||
            (d2 > (gate * gate))) {
            return 0U;   /* 太小是噪声；太大 = 不是在地标附近，当误检不动 */
        }
        /* 平移到地标：横向偏移保持不变，只有沿路径进度被校准 */
        s_x += dx;
        s_y += dy;
        s_st.x_mm = s_x;
        s_st.y_mm = s_y;
        s_lm_fix = sqrt_f(d2);
        s_st.lm_fix = s_lm_fix;   /* 本拍就要能看到，别等到下一拍 */
        return 1U;
    }
}

/* 按给定位置挑出最近的环线与线段下标（内置赛道用）。 */
static void map_select_loop(float x, float y)
{
    float best = 1e9f;
    const int16_t (*best_pts)[2] = 0;
    uint16_t best_n = 0U;
    uint16_t best_i = 0U;

    const MapLoop *tbl = (s_track_sel != 0U) ? kLoopsSmall : kLoops;
    uint16_t tbl_n = (s_track_sel != 0U) ? (uint16_t)MAP_LOOP_SMALL_COUNT
                                         : (uint16_t)MAP_LOOP_COUNT;
    for (uint16_t l = 0U; l < tbl_n; ++l) {
        const MapLoop *lp = &tbl[l];
        for (uint16_t i = 0U; (i + 1U) < lp->n; ++i) {
            float ax = (float)lp->pts[i][0];
            float ay = (float)lp->pts[i][1];
            float ex = (float)lp->pts[i + 1U][0] - ax;
            float ey = (float)lp->pts[i + 1U][1] - ay;
            float dx = x - ax;
            float dy = y - ay;
            float den = (ex * ex) + (ey * ey);
            float t = (den > 1.0f) ? (((dx * ex) + (dy * ey)) / den) : 0.0f;
            float px;
            float py;
            float qx;
            float qy;
            float d2;

            if (t < 0.0f) {
                t = 0.0f;
            } else if (t > 1.0f) {
                t = 1.0f;
            }
            px = ax + (t * ex);
            py = ay + (t * ey);
            qx = x - px;
            qy = y - py;
            d2 = (qx * qx) + (qy * qy);
            if (d2 < best) {
                best = d2;
                best_pts = lp->pts;
                best_n = lp->n;
                best_i = i;
            }
        }
    }

    s_path = best_pts;
    s_path_n = best_n;

    /* 上位机的"顺时针/逆时针"只是把车头掉 180°；这里用车头朝向与该线段正向的
     * 点积判断行驶方向：点积为负说明车头朝的是点序的反方向，就把路径倒着用。
     * 这样两种环绕方向都能跑，上位机协议不用改。 */
    {
        float ax = (float)best_pts[best_i][0];
        float ay = (float)best_pts[best_i][1];
        float ex = (float)best_pts[best_i + 1U][0] - ax;
        float ey = (float)best_pts[best_i + 1U][1] - ay;
        float dot = (ex * cos_deg(s_hd)) + (ey * sin_deg(s_hd));

        /* 环绕方向一律由车头朝向决定：车头朝向是物理事实（手动摆放 + MPOS 指定）。
         * 若让外部参数覆盖成相反方向，就会出现"车头朝 +X、路径往 -X 走"的退化状态：
         * 前视点落在车正后方，小角度近似失效，曲率算不出来，车直冲然后乱转
         * （2026-11-22 实测）。 */
        s_rev = (dot < 0.0f) ? 1U : 0U;
    }

    if (s_rev != 0U) {
        s_st.wp = (uint16_t)((best_n >= 2U) ? (best_n - 2U - best_i) : 0U);
    } else {
        s_st.wp = best_i;
    }
    s_wp_ok = 1U;      /* 这是全局扫描的结果，可以直接当搜索窗口中心 */
    map_update_closed();
    map_build_tangents();
}

void Map_Init(void)
{
    memset(&s_st, 0, sizeof(s_st));
    s_n = 0U;
    s_path = 0;
    s_path_n = 0U;
    s_last_ms = 0U;
    s_x = 0.0f;
    s_y = 0.0f;
    s_hd = 0.0f;
    s_odo = 0.0f;
    s_cnt = 0.0f;
    s_st.mode = MAP_OFF;
    s_map_tuning = ((const uint8_t *)&g_params + offsetof(AppParams, map_cpm));
    s_st.running = 0U;
    Mode3_Reset();
    s_run = 0U;
    s_wp_ok = 0U;
    s_pose_ok = 0U;
    s_closed = 0U;
    s_start_seg = 0U;
    s_armed = 0U;
}

static void mode3_reset_hybrid_control(void)
{
    s_run_ms = 0U;
    s_kappa_f = s_speed_out = 0.0f;
    s_st.speed = s_st.steer = 0.0f;
    s_gap_ms = s_blind_ms = s_lost_ms = s_rec_ms = s_off_ms = s_center_hold_ms = 0U;
    s_lm_pending = s_lm_kind = s_lm_cnt = s_lm_armed = 0U;
    s_lm_arm_ms = 0U;
    s_head = s_lost_mm = s_pos_prev = 0.0f;
    s_photo_ctrl = s_photo_ctrl_prev = 0U;
    s_dskip = 1U;
}

uint8_t Map_RunStart(void)
{
    /* 先卡住三种"发了车也绝对不会动"的状态，否则上位机只看到 OK START、
     * MAP 里 SP=0 STEER=0，会误判成循迹算法有问题。 */
    if ((s_st.ready == 0U) || (s_path == 0) || (s_path_n < 2U)) {
        return 1U;               /* 没有路径：还没点过起点 / 没选到环线 */
    }
    if (s_st.blocked != 0U) {
        return 2U;               /* 车头与路径方向夹角 > 75°，Map_Step 会拒绝驱动 */
    }
    if (s_st.finished != 0U) {
        return 3U;               /* 上一轮已经走到终点：必须重新点起点（MPOS 清 finished） */
    }

    if (segmented_mode()) {
        if (s_path != kFull) return 4U;
        (void)Mode3_Start(map_tbl_idx(s_st.wp) - s_rev, s_x, s_y, s_rev);
        mode3_reset_hybrid_control();
    }
    s_run = 1U;
    s_run_ms = 0U;
    s_kappa_f = 0.0f;
    s_speed_out = 0.0f;          /* 第一拍 Map_Step 里记时刻 */
    s_st.running = 1U;
    s_st.finished = 0U;
    s_last_ms = 0U;
    /* 闭环"跑完一圈"的基准：发车时所在的段。起点在哪都行，跑回这里就停。 */
    s_start_seg = s_st.wp;
    s_armed = 0U;
    s_lap_odo = 0.0f;        /* 本圈里程从发车算起，圈末校准要用 */
    /* 混合模式的丢线状态清零：上一轮残留会让车一发车就降速 */
    s_lost_ms = 0U;
    s_lost_mm = 0.0f;
    s_rec_ms = 0U;
    s_pos_prev = 0.0f;
    s_lm_kind = 0U;
    s_lm_cnt = 0U;
    s_lm_pending = 0U;
    s_lm_fix = 0.0f;
    s_st.lm_fix = 0.0f;
    s_lm_last_kind = 0U;
    s_lm_armed = 0U;
    s_lm_arm_ms = 0U;
    s_head = 0.0f;           /* 车头朝向积分从发车重新计 */
    s_yaw_f = 0.0f;
    s_off_ms = 0U;
    s_pos_hold = 0;
    s_gap_ms = 0U;
    return 0U;
}

void Map_RunStop(void)
{
    s_run = 0U;
    s_st.running = 0U;
    s_st.steer = 0.0f;
    s_st.speed = 0.0f;
    s_st.steer_ff = 0.0f;
    s_st.steer_pos = 0.0f;
    s_st.pose_corr = 0.0f;
    s_st.kappa_raw = 0.0f;
    s_lost_ms = 0U;
    s_lost_mm = 0.0f;
    s_rec_ms = 0U;
    s_st.lost_mm = 0.0f;
    s_st.kappa_path = 0.0f;
    s_lm_kind = 0U;
    s_lm_cnt = 0U;
    s_lm_pending = 0U;
    s_lm_armed = 0U;
    s_lm_arm_ms = 0U;
    s_photo_ctrl = 0U;
    s_photo_ctrl_prev = 0U;
    s_dskip = 0U;
    s_seg_open = 0U;
    s_seg_corner = 0U;
    s_st.zone = 0U;
    s_st.pos_meas = 0.0f;
    s_st.head_int = 0.0f;
    s_st.lm_kind = 0U;
    s_st.lm_armed = 0U;
    s_cp_win = 0U;
    s_cp_idx = 0U;
    s_cp_fix = 0.0f;
    s_seeing = 0U;
    s_blind_ms = 0U;
    s_pos_valid = 0U;
    s_pos_rate = 0.0f;
    s_false_ms = 0U;
    s_false_lost = 0U;
    s_pos_ctrl = 0;
    s_cp_latch = 0U;
    s_cp_latch_ms = 0U;
    s_search_dir = 0;
    s_search_flip = 0U;
    s_search_lock = 0U;
    s_search_hd = 0.0f;
    s_search_deg = MAP_SEARCH_FLIP_GENTLE;
    s_search_ms = 0U;
}

uint8_t Map_IsRunning(void)
{
    return s_run;
}

void Map_SetTrack(uint8_t sel)
{
    s_track_sel = (sel != 0U) ? 1U : 0U;
    s_path = 0;
    s_path_n = 0U;
    s_st.ready = 0U;
    s_st.total = 0U;
    s_st.wp = 0U;
    s_wp_ok = 0U;      /* 换图了，旧段号不能当搜索窗口中心 */
    s_closed = 0U;
    /* 用显式标志判断"摆过位姿没有"，不要用 (x,y) != (0,0)：
     * 车正好被放在原点时那是合法位姿，旧写法会跳过重选环线，
     * 结果 ready 一直是 0、发车直接报没路径。 */
    if (s_pose_ok != 0U) {
        map_select_loop(s_x, s_y);
        s_st.total = s_path_n;
        s_st.ready = (s_path_n >= 2U) ? 1U : 0U;
    }
}

uint8_t Map_GetTrack(void)
{
    return s_track_sel;
}

void Map_SetMode(MapMode m)
{
    /* 切模式一律回到"已选来源但未发车"，必须再按 START 才会动。 */
    s_run = 0U;
    s_st.running = 0U;

    Mode3_Reset();
    s_map_tuning = m == MAP_SEGMENTED ? (const uint8_t *)&g_mode3 : ((const uint8_t *)&g_params + offsetof(AppParams, map_cpm));
    if (m == MAP_OFF) {
        s_st.mode = MAP_OFF;
        s_st.steer = 0.0f;
        s_st.speed = 0.0f;
        return;
    }
    /* 切进地图模式：位姿从上一帧继续。
     * 注意不要在这里把 wp 清零 —— 上位机的操作顺序是「点地图（MPOS）→ 点模式按钮（MODE）」，
     * 也可能是反的。清零会让前视点跳回第一个点（实测 K=0.46、目标在 1.6m 外）。
     * 这里改成：没有手工路径时，按当前位姿重新选一次最近的环线。 */
    s_st.mode = (uint8_t)m;
    s_st.finished = 0U;
    s_last_ms = 0U;          /* 下一拍重新对齐时间基准，避免一次大 dt */

    if (s_n >= 2U) {
        s_path = s_pts;
        s_path_n = s_n;
        s_st.wp = 0U;
        s_wp_ok = 0U;    /* 手工路径从第 0 段开始，不能沿用上一条路径的段号 */
        map_update_closed();
        map_build_tangents();
    } else {
        map_select_loop(s_x, s_y);   /* 内部会建切向表 */
    }
    s_st.total = s_path_n;
    s_st.ready = (s_path_n >= 2U) ? 1U : 0U;
}

MapMode Map_GetMode(void)
{
    return (MapMode)s_st.mode;
}

void Map_ClearPath(void)
{
    s_n = 0U;
    s_path = 0;
    s_path_n = 0U;
    s_st.total = 0U;
    s_st.wp = 0U;
    s_st.ready = 0U;
    s_st.finished = 0U;
    s_wp_ok = 0U;
    s_closed = 0U;
}

uint8_t Map_AddPoint(int16_t x_mm, int16_t y_mm)
{
    if (s_n >= MAP_MAX_PTS) {
        return 0U;
    }
    s_pts[s_n][0] = x_mm;
    s_pts[s_n][1] = y_mm;
    ++s_n;
    s_path = s_pts;              /* 一旦手工下发，就用手工路径 */
    s_path_n = s_n;
    map_update_closed();
    map_build_tangents();
    s_st.total = s_n;
    s_st.ready = (s_n >= 2U) ? 1U : 0U;
    return 1U;
}

void Map_SetPose(int16_t x_mm, int16_t y_mm, float hd_deg)
{
    s_x = (float)x_mm;
    s_y = (float)y_mm;
    s_hd = hd_deg;
    s_st.hd0_deg = hd_deg;
    s_pose_ok = 1U;     /* 位姿由此刻起由外部指定，(0,0) 也是合法值 */
    s_odo = 0.0f;
    s_st.wp = 0U;
    s_st.finished = 0U;
    /* ⚠ 2026-11-25 修的 bug：这里原来只清 finished，没清 s_armed。
     * 跑完一圈后 s_armed 还是 1，用户点地图重新摆位（MPOS）→ finished 清零，
     * 但下一拍 Map_Step 一看"已武装 + 就在发车段附近" → 立刻又置 finished=1。
     * 表现就是：点了地图、再点发车，还是 "ERR map finished"，怎么点都发不出去。
     * 重新摆位必须把"武装"状态一起清掉；起点段由 Map_RunStart 重新记录。 */
    s_armed = 0U;
    s_last_ms = 0U;

    s_wp_ok = 0U;     /* 位姿被挪走了，上一次的段号不再可信 */
    if (s_n >= 2U) {
        /* 手工下发过路径：优先用它（手工路径没有环绕方向概念，固定正序） */
        s_path = s_pts;
        s_path_n = s_n;
        s_rev = 0U;
        map_update_closed();
        map_build_tangents();
    } else {
        /* 否则按位置从内置的三条环线里选最近的一段 */
        map_select_loop(s_x, s_y);   /* 内部会建切向表 */
    }
    s_st.total = s_path_n;
    s_st.ready = (s_path_n >= 2U) ? 1U : 0U;
}

void Map_ResetOdometer(void)
{
    s_odo = 0.0f;
    s_cnt = 0.0f;
}

float Map_GetOdoCounts(void)
{
    return s_cnt;
}

float Map_GetOdoMm(void)
{
    return s_odo;
}

void Map_Step(const PhotoState *photo, const EncoderState *enc,
              float yaw_dps, uint32_t now_ms)
{
    uint32_t dt = 10U;

    if (s_last_ms != 0U) {
        uint32_t d = now_ms - s_last_ms;
        dt = (d < 1U) ? 1U : ((d > 50U) ? 50U : d);
    }
    s_last_ms = now_ms;

    /* ---------- 1. 位姿推算 ---------- */
    {
        float cpm = map_cpm();
        /* speed_l/r 是本拍（10ms）的计数，左右平均就是本拍走过的计数 */
        float ds_counts = (float)((int32_t)enc->speed_l + enc->speed_r) * 0.5f;
        /* 打滑修正：编码器数的是轮子转了多少，不是走了多远。
         * 平衡车在死区附近持续做姿态修正时轮子会空转，推算里程明显偏大
         * （实测"车跑一半、地图已经到底"），用 M_OSCALE 折算。 */
        float oscale = segmented_mode() && Mode3_IsOptical() ? g_mode3.P3_OSCALE
                                                             : map_param(MAP_OFFSET(H3_OSCALE));
        if (segmented_mode() && Mode3_IsOptical()) cpm = g_mode3.P3_CPM;
        float ds_mm = (ds_counts / cpm) * oscale;

        s_odo += ds_mm;
        s_lap_odo += ds_mm;
        s_cnt += ds_counts;
        s_ds_mm = ds_mm;
        {
            float w;

            s_yaw_f += MAP_YAW_LP * (yaw_dps - s_yaw_f);
            w = s_yaw_f;
            if ((w < MAP_YAW_DEAD) && (w > -MAP_YAW_DEAD)) {
                w = 0.0f;
            }
            s_hd += w * ((float)dt * 0.001f);
        }
        s_x += ds_mm * cos_deg(s_hd);
        s_y += ds_mm * sin_deg(s_hd);
    }

    if (segmented_mode() && s_run && Mode3_IsOptical()) {
        uint8_t handoff = Mode3_Step(photo, &s_x, &s_y, &s_hd, yaw_dps,
                                     enc->speed_l, enc->speed_r, (uint16_t)dt, now_ms);
        const Mode3Status *optical = Mode3_Get();
        s_st.x_mm = s_x;
        s_st.y_mm = s_y;
        s_st.hd_deg = s_hd;
        s_st.odo_mm = s_odo;
        s_st.oscale = g_mode3.P3_OSCALE;
        s_st.steer = optical->steer;
        s_st.speed = optical->speed;
        if (Mode3_AtOpticalFinish()) {
            s_st.finished = 1U;
            Map_RunStop();
            return;
        }
        if (handoff) {
            s_st.wp = mode3_boundary_seg(1U);
            s_wp_ok = 1U;
            mode3_reset_hybrid_control();
        }
        return;
    }

    /* ---------- 1.5 光电可信度与丢线计时（只有混合模式用） ----------
     * 这里只统计"线还在不在"，怎么用它留给后面的控制段。
     * 关键点：丢线**不是故障**，是混合模式必须能扛的常态 ——
     * 光电看不到线时，预建图就是唯一的先验，继续按地图走才对。 */
    {
        uint8_t ok;
        uint8_t seeing;
        uint8_t map_open;
        /* 用上一拍的段号查分区表：一拍滞后（10ms、车只走 1~2mm）没有影响。 */
        s_seg_open = map_seg_open(s_st.wp);
        s_seg_corner = map_seg_corner(s_st.wp);
        /* 两种开环合并成一个判断：
         *   拉直段（kFullOpen）—— 车会横穿折返黑带，光电必然乱纠；
         *   弯道（kFullZone）  —— 光电板在车底，看到弯已经晚了。
         * 两者都要求：光电不参与转向、不参与位姿修正、不累计丢线。 */
        map_open = ((s_seg_open != 0U) || (s_seg_corner != 0U)) ? 1U : 0U;

        /* ---- 探头间隙 = 假丢线 ----
         * 光电直接间距比黑带宽度大，黑带正好落在两个探头之间时位图就是
         * 00000，但车其实还在线上。line_track.c 的处理是"保持上次位置、
         * 继续跑 PD"。MODE 3 混合段与普通混合模式各用自己的保持时间。 */
        seeing = ((photo != 0) && (photo->lost == 0U)) ? 1U : 0U;
        s_seeing = seeing;
        /* 连续全白计时：弯道里也累计，给相切点纠偏定力度用 */
        if (seeing != 0U) {
            s_blind_ms = 0U;
        } else if (s_blind_ms < (60000U - (uint16_t)dt)) {
            s_blind_ms = (uint16_t)(s_blind_ms + (uint16_t)dt);
        } else {
            s_blind_ms = 60000U;
        }
        if (seeing != 0U) {
            /* 趋势斜率：pos 每拍变化多少（低通），全白时用来外推。
             * 五路是离散读数（0/±25/±50/…/±100），一跳就是一个 25 的台阶，
             * 所以斜率必须是"每拍的 pos 增量"，不能拿位图本身去算。 */
            if (s_pos_valid != 0U) {
                float d = (float)photo->pos - (float)s_pos_hold;

                s_pos_rate += MAP_POS_RATE_LP * (d - s_pos_rate);
            } else {
                s_pos_rate = 0.0f;
            }
            s_pos_hold = photo->pos;
            s_pos_valid = 1U;
            s_pos_ctrl = photo->pos;
            s_false_ms = 0U;
            s_false_lost = 0U;
            s_gap_ms = segmented_mode() ? MAP_MODE3_GAP_MS : MAP_GAP_MS;
        } else if (s_gap_ms > (uint16_t)dt) {
            s_gap_ms = (uint16_t)(s_gap_ms - (uint16_t)dt);
        } else {
            s_gap_ms = 0U;
        }
        /* ---- 伪丢线判定（2026-11-25 用户要求）----
         * 物理前提：黑带比探头间距窄，带子正好落在两个探头之间时五路全白。
         * 要真正跑到带子外面去，**必须先压过最外侧那一路**（pos=±100）。
         * 所以：
         *   上一帧是 ±100 → 车可能真的出去了 → 真丢线（120ms 后进搜索）
         *   上一帧是内侧   → 带子还在探头列里，**车不会瞬移** → 伪丢线，
         *                    光电环继续跑，永不判丢线
         * 伪丢线的位置用【最近帧的趋势】外推：带子只可能在 pos_hold 两侧
         * 各 ±25 的区间内（跨过一个探头就一定会被看到），所以外推量夹在
         * ±MAP_FALSE_SPAN，超过 MAP_FALSE_LOST_WIN_MS 之后保持不再外推。 */
        s_false_lost = 0U;
        if (!segmented_mode() && (seeing == 0U) && (s_gap_ms == 0U) && (s_pos_valid != 0U) &&
            (s_false_ms < MAP_FALSE_MAX_MS) &&
            (s_pos_hold < 100) && (s_pos_hold > -100)) {
            float est;

            s_false_lost = 1U;
            if (s_false_ms < (uint16_t)(60000U - (uint16_t)dt)) {
                s_false_ms = (uint16_t)(s_false_ms + (uint16_t)dt);
            } else {
                s_false_ms = 60000U;
            }
            if (s_false_ms > MAP_FALSE_LOST_WIN_MS) {
                est = s_pos_ctrl;        /* 外推窗口用完：保持，不再往前推 */
            } else {
                est = (float)s_pos_hold
                    + (s_pos_rate * ((float)s_false_ms * 0.1f));
            }
            if (est > ((float)s_pos_hold + MAP_FALSE_SPAN)) {
                est = (float)s_pos_hold + MAP_FALSE_SPAN;
            } else if (est < ((float)s_pos_hold - MAP_FALSE_SPAN)) {
                est = (float)s_pos_hold - MAP_FALSE_SPAN;
            }
            if (est > 100.0f) {
                est = 100.0f;
            } else if (est < -100.0f) {
                est = -100.0f;
            }
            s_pos_ctrl = (int16_t)est;
        }
        ok = ((seeing != 0U) || (s_gap_ms > 0U) || (s_false_lost != 0U)) ? 1U : 0U;

        /* ---- 地标识别的前置资格（2026-11-25 用户要求）----
         * 只有"上一段直道确实在正中的线上跑稳过"，才允许用地标去拽位姿。
         * 判据就是光电老老实实报 00100（|pos| 在死区里）持续 MAP_LM_ARM_MS。
         *
         * 只在【直道】上累计；进弯道/拉直段之后冻结、不清零 ——
         * 这样"进弯前已经对准"的资格能一直带到弯里的地标上（角点全在弯里）。
         * 回到直道但没居中，就立刻清零重来。 */
        if (map_open == 0U) {
            if ((seeing != 0U) &&
                (s_pos_hold <= MAP_LM_CENTER_POS) &&
                (s_pos_hold >= -MAP_LM_CENTER_POS)) {
                if (s_lm_arm_ms < 60000U) {
                    uint16_t step = (uint16_t)dt;

                    s_lm_arm_ms = ((s_lm_arm_ms > (uint16_t)(60000U - step))
                                   ? 60000U : (uint16_t)(s_lm_arm_ms + step));
                }
            } else {
                s_lm_arm_ms = 0U;
            }
        }
        s_lm_armed = (s_lm_arm_ms >= MAP_LM_ARM_MS) ? 1U : 0U;

        /* 开环段/弯道上本来就不指望光电参与，这里的丢线计时也不能累计 ——
         * 否则跑两段折返、或过一个 1m 长的连续弯，就被 1m 上限判停车。
         * 弯道的降速改由 M_CSPD 显式给出，不再借"丢线降速"这个副作用。 */
        s_photo_ok = ((ok != 0U) && (map_hybrid()) &&
                      (map_open == 0U)) ? 1U : 0U;
        if (s_photo_ok != 0U) {
            if (s_lost_ms > 0U) {
                s_rec_ms = MAP_RECOVER_MS;   /* 刚找回线：进入航向优先窗口 */
                /* 真丢线之后重新看到线：给 s_head 播一个【回正种子】。
                 *
                 * 原来这里写死 s_head = 0，理由是"丢线期间车是按地图走的，
                 * 那段转角不是追线攒下的"。但丢线【之前】为追线转过的角度是真的，
                 * 清零之后 00100 那一刻就没有任何回正出力了 ——
                 *   位置项 |pos|<死区 → e=0；D 项被 s_rec_ms 关掉 900ms；
                 *   航向项又被清零。用户看到的就是"到 00100 没有马上回转"。
                 * 种子取【车头与路径切向的夹角】（见 map_rebound_seed），
                 * 之后由 M_KHD 放大、由居中泄漏(τ≈2s)/过弯衰减自然释放。 */
                s_head = segmented_mode() ? 0.0f : map_rebound_seed();
                s_off_ms = 0U;
            }
            s_lost_ms = 0U;
            s_lost_mm = 0.0f;
        } else if ((s_run != 0U) && (map_hybrid()) &&
                   (map_open == 0U)) {
            uint16_t step = (uint16_t)dt;
            if (s_lost_ms < (60000U - step)) {
                s_lost_ms = (uint16_t)(s_lost_ms + step);
            } else {
                s_lost_ms = 60000U;
            }
            s_lost_mm += s_ds_mm;
        }
        if (s_rec_ms > 0U) {
            s_rec_ms = (dt >= (uint32_t)s_rec_ms) ? 0U
                                                  : (uint16_t)(s_rec_ms - (uint16_t)dt);
        }
        s_st.lost_mm = s_lost_mm;

        /* 弯道门控：**所有弯道都开环，只有直道让光电闭环**（2026-11-25）。
         *
         * 正式赛道直接查 kFullZone 分区表，在线曲率【不参与】——
         * 两把尺子同时判会让边界来回跳，而且在线曲率是前视 150mm 的，
         * 会额外多吃掉一截直道。分区表在生成脚本里就把"弯道 + 前后各 80mm"
         * 一次性标好了，进弯前就关、出弯后才开，起停点是确定的。
         *
         * 小赛道（80x120 调试矩形）没有分区表，退回在线曲率判断。
         * 门限从 0.0025 收到 0.0015：0.0025 对应 R=400mm，而平滑后的
         * 路径曲率峰值只有 0.0021（R≈480mm），整个 L 环漏掉，光电一直
         * 在弯里纠偏 —— 2026-11-25-12:30 的"反打右转"就是这么来的。 */
        {
            if (s_path == kFull) {
                s_photo_ctrl = ((s_seg_open == 0U) && (s_seg_corner == 0U))
                             ? 1U : 0U;
            } else {
                float kap = (s_st.kappa_path < 0.0f)
                          ? -s_st.kappa_path : s_st.kappa_path;

                s_photo_ctrl = (kap < MAP_PHOTO_KAPPA_GATE) ? 1U : 0U;
            }
            /* 刚从弯道切回直道：光电重新接入的第一拍不要打 D 项。
             * 弯道里 e 一直没更新，差分会在这一拍炸出一个假的大值。 */
            if ((s_photo_ctrl != 0U) && (s_photo_ctrl_prev == 0U)) {
                s_dskip = 1U;
            }
            s_photo_ctrl_prev = s_photo_ctrl;
        }
    }

    /* ---------- 1.6 地标检测（十字 / Y 口 / 120°折返 / 直角）----------
     * 光电在弯道里不参与【转向】，但检测地标这个用途一直保留 ——
     * 它是离散的位置事件，能反过来校准地图位姿。只在上升沿记录一次，
     * 真正对齐要等最近点搜索做完（需要当前路径点坐标）。
     * 必须"s_lm_armed"（上一段直道跑正过）才认，见上面的前置资格。 */
    {
        uint8_t kind = map_landmark_kind(photo);

        if (kind != 0U) {
            if (s_lm_kind == kind) {
                if (s_lm_cnt < 250U) {
                    ++s_lm_cnt;
                }
            } else {
                s_lm_cnt = 1U;
            }
            /* 连续 MAP_LM_DEBOUNCE 拍才置待办，且每次特征只触发一次 */
            if ((s_lm_cnt >= MAP_LM_DEBOUNCE) && (s_lm_pending == 0U) &&
                (s_lm_armed != 0U)) {
                s_lm_pending = 1U;
                s_lm_pending_kind = kind;
            }
        } else {
            s_lm_cnt = 0U;
        }
        s_lm_kind = kind;
        s_st.lm_kind = kind;
    }

    s_st.x_mm = s_x;
    s_st.y_mm = s_y;
    s_st.hd_deg = s_hd;
    s_st.rev = s_rev;
    s_st.odo_mm = s_odo;
    s_st.path_len = s_path_len;
    s_st.oscale = map_param(MAP_OFFSET(H3_OSCALE));
    s_st.lm_fix = s_lm_fix;
    s_st.zone = ((s_seg_open != 0U) || (s_seg_corner != 0U)) ? 1U : 0U;
    s_st.pos_meas = 0.0f;
    /* s_st.lm_kind 由 1.6 地标检测每拍直接赋值，这里不能清零 ——
     * 这一段在 1.6 之后执行，清了就把刚识别到的类型覆盖掉了。 */
    s_st.lm_armed = s_lm_armed;
    s_st.cp_win = s_cp_win;
    s_st.cp_fix = s_cp_fix;
    s_st.blind_ms = s_blind_ms;
    s_st.false_lost = s_false_lost;
    s_st.zbits = map_seg_bits(s_st.wp);
    s_st.search_dir = s_search_dir;
    s_st.search_ms = s_search_ms;
    s_st.pos_rate = s_pos_rate;
    s_st.steer = 0.0f;
    s_st.speed = 0.0f;
    s_st.kappa = 0.0f;
    s_st.kappa_path = 0.0f;

    /* 未发车也照常推算前视点/曲率，只是不驱动电机：
     * app_main 只在 Map_IsRunning() 时才把结果交给平衡环。
     * 这样发车前就能从 MAP 回执核对 DS/Ld、K、ST 是否合理。 */
    if ((s_st.mode == MAP_OFF) || (s_path == 0) || (s_path_n < 2U)) {
        return;
    }
    if (s_st.finished != 0U) {
        return;
    }

    /* ---------- 2. 找前视点：最近点 + 沿路径前进 Ld（插值） ----------
     * 不能"取第一个距离 >= Ld 的节点"：
     *   ① 节点间距 200~1400mm 远大于 Ld，取节点会让前视点跳到几百毫米外，
     *      曲率算出 0.1（半径 10mm）这种荒谬值；
     *   ② 车开过某个节点后，那个节点仍然"距离 >= Ld"，下标会卡住不动，
     *      前视点一直指在车身后方（实测 DS=355153、目标 596mm 在背后）。
     * 正确做法：先找路径上离车最近的点，再沿路径往前量 Ld，段内做插值。 */
    {
        /* 前视距离随速度自适应：Ld = K·v，再夹在 [下限, M_LD] 之间。
         * 固定 200mm 时，J1 那种"下行 266mm 再折回"的 V 形路段会被整段跨过 ——
         * 前视点落到对面那条腿上，车直接抄近路（2026-11-22 实测）。
         * 下限 100mm：再短会因为曲率对位置误差过于敏感而左右摆。 */
        float ld = map_param(MAP_OFFSET(H3_LD));
        float min_ld = segmented_mode() && ld < MAP_LD_MIN_MM ? ld : MAP_LD_MIN_MM;
        {
            /* 低速收缩：Ld = 速度 × 每计数毫米数。
             * ⚠ 2026-11-24 修正：原来是 (M_LD, speed×13, 100) 取最小值 ——
             * M_SPEED=6 时 6×13=78 小于 100 的下限，于是 Ld 恒为 100mm，
             * 控制台里的 M_LD=200 根本不起作用。
             * 而 κ = 2·left/Ld²、κ_max = 1/180，Ld=100 时侧偏只要 27.8mm
             * 就顶到限幅 —— 比例段比一个光电间距还窄，控制器一旦跑偏就只会
             * 打满舵。实测 2026-11-24-175904：跑过 5m 后 K 长期钉在 ±0.00556，
             * 曲率减速下限把 SP 压成恒定的 4.2，最后在直角处 BLK 停机。
             * 系数放大到 30 次/计数：6×30=180 不再被下限吃掉；
             * 速度 8 时 240 > M_LD=200，仍然按 M_LD 封顶，高速不抄近道。 */
            float scaled = map_param(MAP_OFFSET(H3_SPEED)) * MAP_LD_PER_COUNT;
            if (scaled < ld) {
                ld = scaled;
            }
            if (ld < min_ld) {
                ld = min_ld;
            }
        }
        uint16_t seg = 0U;
        float seg_t = 0.0f;
        float cx;
        float cy;
        float dx;
        float dy;
        float dist2;
        float entry_speed_cap = INFINITY;

        /* ① 找最近点：窗口优先，窗口里不可信才全局兜底（细节见 map_find_nearest）。
         * 全局扫描 = (s_path_n-1) 段，kFull 有 342 段，每段十几次软浮点调用，
         * 72MHz 无 FPU 下约 4ms —— 占掉 10ms 控制周期的四成。车每拍只前进
         * 1~2mm，所以平时以上一次的段号为中心开 ±MAP_SEARCH_WIN 段的窗口。 */
        map_find_nearest(&seg, &seg_t, &cx, &cy);

        if (segmented_mode() && s_run) {
            uint16_t entry = mode3_boundary_seg(0U);
            /* M02 toward M01 quarter point at forward t=0.224; M27/M28 at reverse t=1-0.727. */
            float entry_t = s_rev ? 0.273f : 0.224f;
            if (seg >= entry && seg <= entry + 8U && (seg > entry || seg_t >= entry_t)) {
                Mode3_EnterOptical(s_hd);
                s_st.speed = s_st.steer = 0.0f;
                return;
            }
            if (seg <= entry) {
                /* The official map is sampled at roughly 50 mm per segment. */
                float remaining = ((float)(entry - seg) + entry_t - seg_t) * 50.0f;
                float approach = g_mode3.H3_PREMM;
                if (remaining < approach) {
                    float ratio = (remaining / approach - 0.25f) * (4.0f / 3.0f);
                    if (ratio < 0.0f) ratio = 0.0f;
                    entry_speed_cap = g_mode3.H3_PRESPD + (g_mode3.H3_SPEED - g_mode3.H3_PRESPD) * ratio;
                }
            }
        }

        /* ---------- ① 地标对齐（十字 / Y 口 / 120°折返 / 直角）----------
         * 只在上升沿触发一次，且必须已经发车、上一段直道已经跑正。
         * 对齐完重新投影一遍，本拍的曲率/前视点就按校准后的位置算。 */
        if ((s_lm_pending != 0U) && (s_run != 0U)) {
            s_lm_pending = 0U;
            /* 拉直的开环段上和角点区里都要放行：
             *   拉直段不让十字/Y口 生效（车横穿好几道黑带，4~5 路全压是常态）；
             *   但 120°折返/直角 恰恰【就在】拉直段和弯道区里，不能一并禁掉。
             * 所以按类型分开判断。 */
            uint8_t allow = (map_seg_open(seg) == 0U) ||
                            (s_lm_pending_kind >= MAP_LM_CORNER120);

            if ((allow != 0U) &&
                (map_landmark_fix(s_lm_pending_kind, seg, cx, cy) != 0U)) {
                s_lm_last_kind = s_lm_pending_kind;
                map_find_nearest(&seg, &seg_t, &cx, &cy);
            }
        }

        {
            const int16_t *pa = map_pt(seg);
            const int16_t *pb = map_pt((uint16_t)(seg + 1U));

            /* ---------- ① 位姿修正（只有混合模式、且不在弯道里）----------
             * 目的：让推算位姿的【横向偏移】跟真实车对齐，否则可视化里的点
             * 和真实位置对不上，pure pursuit 的横向误差也是假的。
             *
             * ⚠ 2026-11-25 修：老写法是
             *       sigma = KPOSE × pos;  每拍都加
             *   它等于给位姿接了一个【积分器】：只要光电还测到偏差，位姿就一直
             *   往同一个方向挪，跟位姿自己现在在哪儿完全无关。pos=50 时每拍
             *   5mm，10ms 一拍就是 500mm/s，几秒钟就把点推出赛道 ——
             *   实测 2026-11-25 10:06：车在 M34→M35 直道（HD≈180°），
             *   左法向正好是 -Y，位姿被一路往 -Y 推（可视化里"点莫名下移"），
             *   随后最近点从 WP=296 跳到 337，进度彻底崩掉。
             *
             * 正确写法是闭环：把【位姿自己的横向偏移】拉向【光电测到的偏移】，
             *   偏差 = 测量值 − 位姿当前值，乘增益，差收敛了就自动停。
             * pos > 0 = 线在车的右侧 -> 车在线的左侧 -> 沿路径左法向的偏移为正。
             * 左法向 = 切向逆时针转 90° = (-ey, ex)。
             * 注意 MAP_POS_MM 是"每个 pos 单位对应多少毫米"，由光电板间距决定，
             * 只有量程意义：值不准只会让位姿的稳态偏移按比例缩一点，不会发散。 */
            /* ---------- 位姿横向融合 = 光电进入控制环的唯一入口（方案 A，2026-11-26）----------
             *
             * 为什么改成这样：以前光电同时走三条路进转向 ——
             *   ① 纯跟踪（位姿）里的横向反馈  ② 光电 P 项 M_KPOS  ③ 纠偏项 M_CPK，
             * 三者测的是同一个"车相对黑带的横向偏移"，在输出端相加。
             * 文献里这叫 redundant/competing feedback，正确做法是【先融合测量、
             * 再进单个控制器】，而不是几路输出相加。
             *
             * 现在：光电只通过【位姿】进来（互补滤波的思想）——
             *   光电 pos  →  不漂但量化粗糙  →  用来长期拽位姿（这里）
             *   编码器+陀螺 → 平滑但会漂     →  纯跟踪的高频响应
             * 融合权重按场景给：相切点/辅助区最信光电，普通弯道降一半，
             * 拉直段（黑带是折线碎片，pos 没意义）完全不用。
             * 每拍修正量还要限幅，防止一个离散读数把位姿拽飞。 */
            /* 饱和扩展量：默认每拍回落，只有 |pos| 顶格时才会被推上去。
             * 放在融合块外面，这样"看不到线 / 拉直段"时它也会自然泄掉。 */
            s_pos_ext *= MAP_POS_EXT_DECAY;
            if (s_pos_ext > MAP_POS_EXT_MAX) {
                s_pos_ext = MAP_POS_EXT_MAX;
            } else if (s_pos_ext < -MAP_POS_EXT_MAX) {
                s_pos_ext = -MAP_POS_EXT_MAX;
            }

            if ((map_hybrid()) && (photo != 0) && (photo->lost == 0U) &&
                (map_param(MAP_OFFSET(H3_KPOSE)) != 0.0f)) {
                float w = MAP_KPOSE_TRUST;

                if (segmented_mode()) {
                    w = s_photo_ctrl ? 1.0f : 0.0f;
                } else if (s_seg_open != 0U) {
                    w = 0.0f;                      /* 拉直段：不用 */
                } else if ((map_near_checkpoint(seg) != 0U) ||
                           (map_seg_assist(seg) != 0U)) {
                    w = MAP_KPOSE_BOOST;           /* 相切点 / 辅助区：加倍信任 */
                } else if (s_seg_corner != 0U) {
                    w = MAP_KPOSE_CORNER;          /* 普通弯道：降一半 */
                }
                if (w > 0.0f) {
                    float ex = (float)pb[0] - (float)pa[0];
                    float ey = (float)pb[1] - (float)pa[1];
                    float len = sqrt_f((ex * ex) + (ey * ey));

                    if (len > 0.5f) {
                        float nx = -ey / len;          /* 左法向 x */
                        float ny = ex / len;           /* 左法向 y */
                        float d_pose = ((s_x - cx) * nx) + ((s_y - cy) * ny);
                        float d_meas = (float)s_pos_hold * MAP_POS_MM;

                        /* 饱和累积：|pos| 顶格说明真值超出 ±25mm 量程，
                         * 按限速继续往同方向推（见 MAP_POS_SAT 的注释）。 */
                        if (!segmented_mode() && ((s_pos_hold >= (int16_t)MAP_POS_SAT) ||
                            (s_pos_hold <= -(int16_t)MAP_POS_SAT))) {
                            s_pos_ext += ((s_pos_hold > 0) ? 1.0f : -1.0f)
                                         * MAP_POS_EXT_RATE * (float)dt;
                            if (s_pos_ext > MAP_POS_EXT_MAX) {
                                s_pos_ext = MAP_POS_EXT_MAX;
                            } else if (s_pos_ext < -MAP_POS_EXT_MAX) {
                                s_pos_ext = -MAP_POS_EXT_MAX;
                            }
                        }
                        if (!segmented_mode()) d_meas += s_pos_ext;

                        {
                            float corr = map_param(MAP_OFFSET(H3_KPOSE)) * w * (d_meas - d_pose);

                            if (!segmented_mode() && corr > MAP_KPOSE_MAX_CORR) {
                                corr = MAP_KPOSE_MAX_CORR;
                            } else if (!segmented_mode() && corr < -MAP_KPOSE_MAX_CORR) {
                                corr = -MAP_KPOSE_MAX_CORR;
                            }
                            s_x += nx * corr;
                            s_y += ny * corr;
                            s_st.pose_corr = corr;
                            s_st.x_mm = s_x;
                            s_st.y_mm = s_y;
                        }
                    }
                }
            }

        }

        /* ①' 方向一致性保护：车头与所在段方向夹角超过 75 度就不驱动。
         * 这种状态下前视点在车身后方，pure-pursuit 的小角度近似完全失效，
         * 硬驱动只会让车原地打转。宁可停住等用户重新摆位。 */
        {
            const int16_t *qa = map_pt(seg);
            const int16_t *qb = map_pt((uint16_t)(seg + 1U));
            float ex = (float)qb[0] - (float)qa[0];
            float ey = (float)qb[1] - (float)qa[1];
            float len = sqrt_f((ex * ex) + (ey * ey));
            float dot = (ex * cos_deg(s_hd)) + (ey * sin_deg(s_hd));
            /* 混合模式不停：那里有光电这一路绝对位置在纠，而且丢线恢复逻辑
             * 本来就是"偏了也继续找"。硬停一道，等于把用户要的"别动不动就停"
             * 又堵回去。纯开环没有外部观测，才需要这道保护。 */
            if ((!map_hybrid()) && (len > 0.5f) &&
                ((dot / len) < 0.26f)) {   /* cos75° */
                s_st.blocked = 1U;
                return;
            }
            s_st.blocked = 0U;
        }

        /* ② 终点判定。
         * 闭环：回到「发车时所在的那一段」算跑完一圈。
         *   必须先离开起点 ≥MAP_ARM_SEGS 段才武装，否则一起步就满足条件。
         *   不能用"到达最后一个点"—— 闭环的首尾是同一个点，那样只有正好
         *   从发车线起步才算一圈；从别处起步就会跑半个弯就被判终点
         *   （2026-11-24 实车：从第 268 段起步，3640mm 就停了）。
         * MODE 2 到圈末校准里程后重置本圈计数和武装状态，继续跑下一圈。
         * 开链（手工 MAPP 且首尾不重合）：仍然按"到最后一个点附近"判。 */
        if (s_closed != 0U && (!segmented_mode() || s_run)) {
            uint16_t d = map_seg_dist(seg, s_start_seg);
            /* 武装阈值按环长取 1/4，不能写死段数：
             * 小图只有 72 段，环上两点的最大距离也才 36 段，写死 20 尚可，
             * 但再短的闭环就永远武装不了。 */
            uint16_t arm = (uint16_t)((s_path_n - 1U) / 4U);
            if (arm < 4U) {
                arm = 4U;
            }
            if (d > arm) {
                s_armed = 1U;
            } else if ((s_armed != 0U) && (d <= 1U) &&
                       (!segmented_mode() || !Mode3_StartedOptical())) {
                /* 回到起点 = 真实里程必然等于路径长：趁这一刻把 M_OSCALE
                 * 按本圈实测打滑修正一次（见 map_lap_calibrate）。 */
                if (!segmented_mode()) map_lap_calibrate();
                if (s_st.mode == MAP_HYBRID) {
                    s_lap_odo = 0.0f;
                    s_armed = 0U;
                } else {
                    s_st.finished = 1U;
                    Map_RunStop();
                    return;
                }
            }
        } else if (s_closed == 0U && (seg + 1U) >= (s_path_n - 1U)) {
            const int16_t *pl = map_pt((uint16_t)(s_path_n - 1U));
            float ex = (float)pl[0] - s_x;
            float ey = (float)pl[1] - s_y;
            if (((ex * ex) + (ey * ey)) < (MAP_FINISH_MM * MAP_FINISH_MM)) {
                s_st.finished = 1U;
                /* 走到终点就真正退出「运行」：只做平衡，不再有速度/转向指令。
                 * 原来只置 finished，s_run 还是 1 —— 上报 RUN=2（在跑）、
                 * 实际 SP=0 STEER=0，上位机看不出已经结束，再点发车也会
                 * 静默无动作（Map_Step 因为 finished 直接 return）。
                 * 要再跑必须重新点一次起点（MPOS 会清掉 finished）。 */
                Map_RunStop();
                return;
            }
        }

        /* ③ 从最近点沿路径前进 Ld，段内插值出前视点。
         * 绕环/到底的处理都在 map_walk_fwd 里（闭环接回第 0 点继续量，
         * 否则快过发车线时前视点被截在末点上，DS 从 Ld² 掉到几十毫米）。
         * 注意起点用 seg_t 插值后的最近点，不是 seg 的顶点。 */
        map_walk_fwd(seg, seg_t, ld, &cx, &cy);

        dx = cx - s_x;
        dy = cy - s_y;
        dist2 = (dx * dx) + (dy * dy);
        s_st.tgt_d2 = dist2;

        {
            float kappa;
            float speed = map_param(MAP_OFFSET(H3_SPEED));
            float v_mm_s;
            float omega;
            float steer;
            float c;
            float sn;
            float left_mm;
            uint8_t corr_zone;   /* 本拍允许"丢线找线"纠偏（见 5''） */

            /* ---------- 3. 曲率 ----------
             * 把「车→前视点」向量转到车体系，取左向分量：
             *   left = -dx·sin(hd) + dy·cos(hd)
             * 小角度近似下 sin(α) ≈ left / Ld，于是
             *   κ = 2·sin(α)/Ld ≈ 2·left / Ld²
             * 这样完全不需要 atan2 / sqrt / sinf。 */
            c = cos_deg(s_hd);
            sn = sin_deg(s_hd);
            left_mm = (-dx * sn) + (dy * c);
            kappa = 2.0f * left_mm / (ld * ld);
            if (kappa > MAP_KAPPA_MAX) {
                kappa = MAP_KAPPA_MAX;
            } else if (kappa < -MAP_KAPPA_MAX) {
                kappa = -MAP_KAPPA_MAX;
            }
            /* 低通：κ 从位姿噪声放大后直接串到目标速度，不滤波会让速度目标
             * 在 5.7~6.5 之间持续跳动，表现为"直道莫名发抽"。 */
            s_st.kappa_raw = kappa;
            s_kappa_f += MAP_KAPPA_ALPHA * (kappa - s_kappa_f);
            kappa = s_kappa_f;
            s_st.kappa = kappa;

            /* ---------- 7'. 按【路径几何曲率】限速（下面算 v 要用到）----------
             *   v_max = sqrt(a_lat / κ_path)
             * κ_path 是路径本身的曲率（map_path_kappa），与车偏了多少无关：
             * 直道 ≈0 → 封顶 M_SPEED；直角 κ≈1/150 → 降到 M_SPEED_MIN 附近。
             * 窗口中心在车前方 MAP_CURV_WIN(150mm)，所以减速发生在进弯之前。
             * 之前是按控制曲率 κ 打折（r/350 夹在 0.70~1.00）：车一偏就饱和，
             * 于是全程恒被压到 0.70、SP 钉在 4.2 —— 直道也慢、弯道也没真减速。 */
            {
                float kp = map_path_kappa(seg, seg_t);
                float ak = (kp < 0.0f) ? -kp : kp;
                float vcap = map_param(MAP_OFFSET(H3_SPEED));
                float vmin = map_param(MAP_OFFSET(H3_MIN));
                float alat = map_param(MAP_OFFSET(H3_ALAT));

                if (alat < 10.0f && !segmented_mode()) {
                    alat = 10.0f;
                }
                if (vmin < 0.0f) {
                    vmin = 0.0f;
                }
                if (vmin > vcap) {
                    vmin = vcap;
                }
                if (ak > 1.0e-6f) {
                    /* sqrt(a/κ) 得到 mm/s，再换算成 counts/10ms */
                    vcap = sqrt_f(alat / ak) * map_cpm() * 0.01f;
                    if (vcap > map_param(MAP_OFFSET(H3_SPEED))) {
                        vcap = map_param(MAP_OFFSET(H3_SPEED));
                    }
                }
                if (vcap < vmin) {
                    vcap = vmin;
                }
                speed = vcap;
                s_st.kappa_path = kp;
            }

            /* ---------- 4/5. 角速度 → 左右轮速差 → 目标速差 ----------
             * 符号（2026-11-23 用小图实车日志重新核对，推翻 11-22 的结论）：
             * steer 是左右轮目标速差，steer > 0 = 左轮更快 = 车头右转（顺时针）。
             * 日志同一帧：TUR=+43.5、PL=-76/PR=-32（左轮更快）时 GZ=-175 度/秒（顺时针）；
             * STEER=-4 时 HD 在增加（逆时针）。可见 GZ>0 逆时针、steer>0 右转，
             * 与 line_track 的 pos>0（线在右）、steer>0、右转一致。
             * ω>0 是左转，所以 steer 取负。11-22 的「steer>0 是左转」会让前馈和
             * 偏航阻尼同时变成正反馈。 */
            v_mm_s = speed * 100.0f / map_cpm();
            s_st.steer_pos = 0.0f;

            if ((map_hybrid()) && (s_photo_ok != 0U) && (s_photo_ctrl != 0U)) {
                /* ---- 混合模式（看得到线）：曲率前馈 + 光电横向 + 航向保持 ----
                 * 前馈只用路径几何曲率（有符号），不含横向/航向修正，
                 * 这样和光电那一项职责不重叠。 */
                {
                    float kap = (s_st.kappa_path < 0.0f)
                              ? -s_st.kappa_path : s_st.kappa_path;
                    float t = (kap - MAP_FF_K1) / (MAP_FF_K2 - MAP_FF_K1);
                    float w;

                    if (t > 1.0f) {
                        t = 1.0f;
                    } else if (t < 0.0f) {
                        t = 0.0f;
                    }
                    w = 1.0f - ((1.0f - MAP_FF_CORNER) * t);

                    steer = -s_st.kappa_path * v_mm_s * map_param(MAP_OFFSET(H3_TRACK))
                            * map_cpm() * 0.01f;
                    steer *= map_param(MAP_OFFSET(H3_KFF)) * w;
                }
                s_st.steer_ff = steer;
                omega = v_mm_s * s_st.kappa_path;   /* 路径要求的角速度 rad/s */

                if (s_photo_ok != 0U) {
                    /* 伪丢线时 s_pos_ctrl 是外推值（见 MAP_FALSE_LOST_WIN_MS），
                     * 正常时它等于当前读数；用它的意义是"带子在两个探头之间"
                     * 那几拍仍然有方向可循，而不是死死咬住上一帧。 */
                    float e = (float)(segmented_mode() ? s_pos_hold : s_pos_ctrl);

                    /* 死区：只有线居中（00100 这类）才置零，抑制直道抖动 */
                    if ((e > -MAP_POS_DEAD) && (e < MAP_POS_DEAD)) {
                        e = 0.0f;
                    }
                    /* P：把车拉回线上。找回线的 900ms 内不打 D ——
                     * 那段时间 pos 会在 -100/+100 之间甩，D 项会打反方向。 */
                    s_st.steer_pos = map_param(MAP_OFFSET(H3_KPOS)) * e;
                    s_st.pos_meas = e;
                    if ((s_rec_ms == 0U) && (s_dskip == 0U)) {
                        s_st.steer_pos += map_param(MAP_OFFSET(H3_KPD)) * (e - s_pos_prev);
                    }
                    s_dskip = 0U;
                    s_pos_prev = e;

                    /* ---------- 车头朝向积分：照搬 line_track.c 的 s_head ----------
                     * 对偏航角速度积分 = "为了追这条线，车头一共转了多少度"。
                     * 线居中时缓慢泄漏（τ≈2s），过弯时快速衰减（τ≈200ms），
                     * 输出 steer += M_KHD × s_head —— 这就是光电模式里
                     * 「纠偏后把攒下的转角在 00100 时还回去」的那一项。
                     *
                     * 为什么不继续用"地图切向当绝对基准"：
                     *   ① 地图在直角处是平滑圆弧，弯里的切向是个中间角；
                     *   ② 前提是位姿的段号是对的，位姿一漂就把车往错方向扳。
                     * 光电模式这套积分不依赖外部基准，实测能工作，混合模式
                     * 直接复用同一套，行为才一致。 */
                    {
                        float magp = (e < 0.0f) ? -e : e;
                        uint16_t step = (uint16_t)dt;

                        s_head += yaw_dps * ((float)dt * 0.001f);
                        if (s_head > MAP_HEAD_MAX) {
                            s_head = MAP_HEAD_MAX;
                        } else if (s_head < -MAP_HEAD_MAX) {
                            s_head = -MAP_HEAD_MAX;
                        }
                        if (magp < MAP_POS_DEAD) {
                            s_head *= MAP_HEAD_LEAK;
                        }
                        if (magp >= MAP_HEAD_CURVE_POS) {
                            if (s_off_ms < (60000U - step)) {
                                s_off_ms = (uint16_t)(s_off_ms + step);
                            }
                        } else {
                            s_off_ms = 0U;
                        }
                        /* 过弯 400ms 之后让位给 P 项，否则会和横向修正对冲 */
                        if (s_off_ms > MAP_HEAD_CURVE_MS) {
                            s_head *= MAP_HEAD_CURVE_DECAY;
                        }
                        /* 航向项只在"接近正中"时出力（2026-11-26 用户要求）。
                         * 它的职责是把"为了追线攒下的转角"在回到 00100 时还回去；
                         * 一旦 |pos| 很大，横向 P 项才是主力，航向项再出力就是
                         * 拿一个恒定偏置去和 P 项对冲。
                         * 实测 11-26 20:12 日志 WP=335：POS=-50（该往左纠 -2.5），
                         * 但 STP 只有 -0.8 —— 差的 1.7 正好是
                         *   M_KHD(0.25) × HDI(7°) = +1.75，方向还相反。
                         * 所以按 |pos| 线性压到 0：|pos|=0 时满额，|pos|≥100 时不出力。 */
                        if (segmented_mode()) {
                            s_st.steer_pos += g_mode3.H3_KHD * s_head;
                        } else {
                            float head_scale = 1.0f - (magp * 0.01f);

                            if (head_scale < 0.0f) {
                                head_scale = 0.0f;
                            }
                            s_st.steer_pos += map_param(MAP_OFFSET(H3_KHD)) * s_head * head_scale;

                            /* ---------- 航向误差回正（2026-11-26 用户要求）----------
                             * 用户："直道纠偏后到 00100 马上反打回正，完全看不到现象"。
                             * 上面那一项是【积分】出来的（滞后，且直道上只有 ~1 个计数），
                             * 这里改用【直接测量】：车头相对路径切向歪了多少度。
                             *   cross = tx·sin(hd) − ty·cos(hd) ≈ sin(车头 − 路径)
                             *   车头偏左(cross>0) → 输出正 → 右打，正好回正。
                             * 乘同一个 head_scale（1-|pos|/100）：所以它只在中线附近出力，
                             * 一旦把车推离中心自己就衰减 —— 天然不会 windup。
                             * 上限 ±MAP_HD_TERM_MAX，防止位姿航向漂了就甩头。 */
                            if (seg < (uint16_t)sizeof(s_tx)) {
                                float tx = (float)s_tx[seg] * 0.01f;
                                float ty = (float)s_ty[seg] * 0.01f;

                                if ((tx != 0.0f) || (ty != 0.0f)) {
                                    float cross = (tx * sin_deg(s_hd)) -
                                                  (ty * cos_deg(s_hd));
                                    float hd_term = MAP_KHDPOSE * cross * 57.29578f
                                                    * head_scale;

                                    if (hd_term > MAP_HD_TERM_MAX) {
                                        hd_term = MAP_HD_TERM_MAX;
                                    } else if (hd_term < -MAP_HD_TERM_MAX) {
                                        hd_term = -MAP_HD_TERM_MAX;
                                    }
                                    s_st.steer_pos += hd_term;
                                }
                            }
                        }
                    }
                    steer += s_st.steer_pos;
                }
            } else {
                /* ---- 纯开环，或混合模式【丢线】：pure pursuit 跟踪推算位姿 ----
                 * 丢线时这是唯一的信息源。推算位姿会漂，但它是连续的、方向对的，
                 * 跟着地图走比瞎转更容易自己回到线上 —— 这就是"用预建图找线"。
                 * 等光电重新看到线，下一拍就自动切回"光电为主"的那一支。 */
                omega = v_mm_s * kappa;                    /* rad/s，逆时针为正 */
                steer = -omega * map_param(MAP_OFFSET(H3_TRACK)) * map_cpm() * 0.01f;
                steer *= map_param(MAP_OFFSET(H3_KFF));
                s_st.steer_ff = steer;
            }

            /* ---------- 5'. 偏航阻尼：只压【多转的那部分】----------
             * ⚠ 2026-11-25 重要修正。原来写的是 steer += M_KYAW × yaw_dps，
             * 即"不管该不该转，只要在转就压"。但前馈增益是
             *   W·cpm·0.01 = 195×3.41×0.01 = 6.65 计数/(rad/s) = 0.116 计数/(°/s)
             * 而 M_KYAW=0.06 就是 0.06 计数/(°/s) —— 相当于前馈的 52%，
             * 等于每个弯都把转向命令砍掉一半，车当然往弯外跑。
             * 用户把它调到 0.15（前馈的 129%）后，车干脆朝弯的反方向打，
             * L04 出现史上最大外偏。实测日志就是证据：
             *   WP=311  STF=-4.0（要左转）  而 ST=-1.7（实际只给了 42%）
             * 正确写法是拿【路径要求的角速度】当参考，只压偏差：
             *   转得比要求多 → 阻尼出力；跟得上 → 阻尼为 0，不拖后腿。 */
            {
                float yaw_want = omega * 57.29578f;   /* rad/s → °/s */

                steer += map_param(MAP_OFFSET(H3_KYAW)) * (yaw_dps - yaw_want);
            }

            /* ---------- 5''. 环岛相切点纠偏（2026-11-25 用户要求）----------
             * 只在 kFullCp 那几个窗口里动作（两个六边形环，每条边的中段），
             * 其余路段完全不动 —— 弯道仍然是纯预建图开环。
             *
             * 判据（用户原话）：
             *   00100  → 跑得好，不干预
             *   01000 / 00010 / 01000 这类偏出的 → 按幅度成比例补
             *   00000  → 跑得特别偏，要结合上下文判断偏内还是偏外
             *
             * "上下文"用的是这一拍的转向命令方向 s_st.steer_ff：
             * 弯道里跑偏几乎总是跑外，所以往弯心补（和 steer_ff 同向），
             * 力度随丢线里程增长到满、但不更狠。 */
            s_cp_fix = 0.0f;
            s_cp_idx = map_near_checkpoint(seg);
            s_cp_win = (s_cp_idx != 0U) ? 1U : 0U;
            s_assist = map_seg_assist(seg);
            s_st.assist = s_assist;
            /* 纠偏区 = 光电辅助区 ∪ 相切点窗口 ∪ 直道闭环段本身。
             * 用户要求"只要在闭环段，丢线就必须有纠偏"：只看 assist/cp 会漏掉
             * 那 6 段闭合直道（WP 9-27 / 36-42 / 161-165 / 276-289 / 298-303 /
             * 334-340）—— 那里光电本来就在闭环，一丢线却没有下文，
             * 正是用户看到"闭环段丢线不纠"的地方。 */
            if (segmented_mode()) {
                float e = 0.0f;
                if (s_cp_win || s_assist) {
                    if (s_seeing || s_gap_ms) {
                        e = (float)s_pos_hold;
                        if (s_seeing && e > -MAP_CP_DEAD && e < MAP_CP_DEAD) e = 0.0f;
                    } else if (!s_seg_open && s_blind_ms >= 400U) {
                        e = 100.0f * clampf((float)s_blind_ms / 1500.0f, 0.0f, 1.0f);
                        if (s_st.kappa_path < 0.0f) e = -e;
                    }
                }
                s_cp_fix = g_mode3.H3_CPK * e;
                steer += s_cp_fix;
                s_st.cp_fix = s_cp_fix;
                s_st.cp_win = s_cp_win;
            } else {
            corr_zone = (((s_cp_win != 0U) || (s_assist != 0U) ||
                          ((s_seg_open == 0U) && (s_seg_corner == 0U))) ? 1U : 0U);
            if (s_photo_ok == 0U) {
                /* 光电那一支不跑时它不会写 pos_meas，这里补上"最后读数"，
                 * 否则 MAP 行里的 POS 永远是 0，没法判断纠偏方向对不对。 */
                s_st.pos_meas = (float)s_pos_ctrl;
            }
            /* ---------- 纠偏动作锁存 ----------
             * 触发：在纠偏区里、而且偏差出了死区。
             * 触发之后【不再看区段】：车开出触发它的区段也继续做，直到
             *   · 偏差回到死区（做完了），或
             *   · 做了 MAP_CP_LATCH_MS（2s，防止回不正时死咬），或
             *   · 真丢线（交给下面的搜索锁存）。
             * 用户原话："在闭环段发出的纠偏动作，必须完全执行完才归还地图；
             * 即使车头已经开进开环区间，也要把这个动作做完。" */
            /* ⚠ 这里不能用 s_photo_ok 当判据：弯道里 s_photo_ok 恒为 0
             * （map_open=1），但相切点/辅助区的纠偏恰恰全在弯道里 ——
             * 用 s_photo_ok 会把弯里的纠偏整个清掉（实测 cp_fix 从 ±4 变 0）。
             * 真正的"交棒给搜索"条件是【真丢线】：没看到线、也不是探头间隙、
             * 也不是伪丢线。 */
            if ((s_seeing == 0U) && (s_gap_ms == 0U) && (s_false_lost == 0U)) {
                s_cp_latch = 0U;                 /* 真丢线：纠偏收尾，交给搜索 */
                s_cp_latch_ms = 0U;
            } else if (s_cp_latch == 0U) {
                /* 只有【在纠偏区里】才允许开始一个新动作。 */
                if ((corr_zone != 0U) &&
                    ((s_pos_ctrl > (int16_t)MAP_CP_DEAD) ||
                     (s_pos_ctrl < -(int16_t)MAP_CP_DEAD))) {
                    s_cp_latch = 1U;
                    s_cp_latch_ms = 0U;
                }
            } else if (((s_pos_ctrl <= (int16_t)MAP_CP_DEAD) &&
                        (s_pos_ctrl >= -(int16_t)MAP_CP_DEAD)) ||
                       (s_cp_latch_ms >= MAP_CP_LATCH_MS)) {
                s_cp_latch = 0U;                 /* 回正了 / 做太久了：交回地图 */
                s_cp_latch_ms = 0U;
            } else if (s_cp_latch_ms < (uint16_t)(60000U - dt)) {
                s_cp_latch_ms = (uint16_t)(s_cp_latch_ms + dt);
            } else {
                s_cp_latch_ms = 60000U;
            }

            if ((map_param(MAP_OFFSET(H3_CPK)) != 0.0f) && (s_cp_latch != 0U)) {
                s_cp_fix = map_param(MAP_OFFSET(H3_CPK)) * (float)s_pos_ctrl;
                /* 全白超过探头间隙之后不再给比例项 —— 交给 5''' 的搜索接管。 */
                /* ---------- 上限①：绝对值 ----------
                 * 五路光电是 5 个离散值（-100/-50/0/+50/+100），
                 * M_CPK=0.05 时满偏 CPF = ±5.0，而差速限幅只有 ±10.8 ——
                 * 一个离散读数就能拿走 46% 的转向权。压到 ±2.0。 */
                if (s_cp_fix > MAP_CP_MAX) {
                    s_cp_fix = MAP_CP_MAX;
                } else if (s_cp_fix < -MAP_CP_MAX) {
                    s_cp_fix = -MAP_CP_MAX;
                }
                /* ---------- 上限②：不许把地图的转向抵掉 ----------
                 * 实测 WP=5：STF=-4.9（要左转）而 CPF=+5.0，净转向只剩 -1.9；
                 * WP=7：STF=-6.5 被抵到 -3.2。用户看到的就是
                 * "M01~M02 该左转却没转"、"M15~M16 该转不转、到 M16 才转"。
                 * 允许同向加力，反向最多抵掉 40%。
                 *
                 * ⚠ 2026-11-25 加【可信度豁免】：这个上限会把"车真的偏到线外"
                 * 也一起压掉。实测 19:46 日志，L02~L01（环岛内偏内）：
                 *   WP=328 POS=+100 STF=-4.4 CPF=+2.3 → ST=-3.4（还在往内转）
                 *   WP=329 POS=+100 STF=-3.3 CPF=+2.0 → ST=-3.1
                 * 用户："L01 到 L02 开始偏内，却没有向外纠偏"。原因就是
                 * 地图要的 -4.4 加上限幅后的 +2.0，净转向仍然是负的（往内）。
                 * 所以：只要读数【持续同侧】够久、而且偏得够狠，就不吃这道上限，
                 * 并且改为由纠偏【接管】转向 —— 否则 STF+4.0 永远抵不过一个
                 * -4.4 的弯，车只会被拉直、不会往外走。 */
                {
                    float sm = (steer < 0.0f) ? -steer : steer;
                    float lim = MAP_CP_OPPOSE_FRAC * sm;

                    if (lim < MAP_CP_OPPOSE_MIN) {
                        lim = MAP_CP_OPPOSE_MIN;
                    }
                    if (((s_cp_fix > 0.0f) && (steer < 0.0f)) ||
                        ((s_cp_fix < 0.0f) && (steer > 0.0f))) {
                        if (s_cp_fix > lim) {
                            s_cp_fix = lim;
                        } else if (s_cp_fix < -lim) {
                            s_cp_fix = -lim;
                        }
                    }
                }
                /* ⚠ 2026-11-26 方案 A：纠偏【不再】加到转向输出上。
                 * s_cp_fix 仍然照算，只当诊断量（MAP 行的 CPF），
                 * 用来和新方案对比"如果还按老办法会出多少力"。
                 * 光电真正进入控制环的入口是上面的【位姿横向融合】。 */
                /* steer += s_cp_fix; */
            }

            /* ---------- 5'''. 丢线搜索（照抄 line_track.c:776-819）----------
             * 与上面那段的职责区分：
             *   · 看得到线 / 探头间隙  → 5'' 的比例项（按 |pos| 出力）
             *   · 真全白              → 这里，接管转向，朝"最后看到线的那一侧"
             *                            用固定大差速一直转，转头够角度翻一次
             * 用户在 2026-11-25 明确要求："搜索期间接管地图转向，
             * 找到线且回正后返回地图模式，翻向判据和光电模式一致"。 */
            if (s_seeing != 0U) {
                /* 看到线 → 搜索结束，下一拍就自动回地图模式。
                 * s_photo_ok 在 1.5 已经置 1，闭环/纯跟踪各自接回去。 */
                s_search_dir = 0;
                s_search_flip = 0U;
                s_search_lock = 0U;
                s_search_ms = 0U;
            } else if ((s_gap_ms > 0U) || (s_false_lost != 0U)) {
                /* 探头间隙 / 伪丢线都不算丢线，不启动搜索。
                 * 伪丢线判据见 1.5：上一帧不是最外侧那一路、且没超过
                 * MAP_FALSE_MAX_MS。切点上"带子卡在两个探头之间"就是这种情况，
                 * 以前它会误触发搜索，把转向直接打到 ±8。 */
            } else if ((corr_zone == 0U) && (s_search_dir == 0)) {
                /* 【不在用户指定的纠偏区】里就不【启动】搜索。
                 * 2026-11-25 曾放开成"只要不是拉直段就搜"（提交 3fb2190），
                 * 结果弯道里（十字环）也开搜，实测"第一个十字环线就出现
                 * 错误的纠偏、车没法正常跑"，用户要求恢复成
                 * "只有我规定的一些片段是闭环段"。
                 * 已经在跑的搜索仍然不在这里取消 —— "开始的动作必须做完"。 */
            } else if (s_search_lock != 0U) {
                /* 上一次已经找过 8 秒还没找到：这次先用地图跑，等真看到线再解锁 */
            } else if (s_search_dir == 0) {
                if (s_blind_ms >= MAP_SEARCH_ON_MS) {
                    /* 方向 = 丢线前最后一帧的 pos（用户原话：
                     * "最后一帧是 10000 说明得往左找线"）。
                     * 落在死区里（正中丢线）就和光电模式一样默认往右。 */
                    s_search_dir = (s_pos_hold > (int16_t)MAP_CP_DEAD) ? (int8_t)1
                                 : ((s_pos_hold < -(int16_t)MAP_CP_DEAD) ? (int8_t)-1
                                                                         : (int8_t)1);
                    s_search_flip = 0U;
                    s_search_hd = s_hd;
                    s_search_ms = 0U;
                    s_search_deg = (s_seg_corner != 0U) ? MAP_SEARCH_FLIP_SHARP
                                                        : MAP_SEARCH_FLIP_GENTLE;
                }
            } else {
                float d;

                if (s_search_ms < (uint16_t)(60000U - dt)) {
                    s_search_ms = (uint16_t)(s_search_ms + dt);
                } else {
                    s_search_ms = 60000U;
                }
                d = s_hd - s_search_hd;
                if (d < 0.0f) {
                    d = -d;
                }
                /* 只翻一次：翻过去之后就一直朝那边扫，直到找到线或超时。
                 * 反复翻只会让车在找不到线时来回打转（line_track 的注释结论）。 */
                if ((s_search_flip == 0U) && (d >= s_search_deg)) {
                    s_search_dir = (int8_t)(-s_search_dir);
                    s_search_flip = 1U;
                }
                if (s_search_ms >= MAP_SEARCH_TIMEOUT_MS) {
                    /* 8 秒还没扫到：交回地图。不停车 —— 用户要求
                     * "偏了也不要触发保护不跑"。lock 住，防止每拍重开。 */
                    s_search_dir = 0;
                    s_search_lock = 1U;
                }
            }

            /* ---------- 5''''. 拉直段里全白的规则纠偏 —— 【已停用】----------
             * 2026-11-25 当过一版（提交 3a085c9），实测"在第一个十字环线就出现
             * 错误的纠偏、车没法正常跑"，用户要求关掉，恢复成
             * "只有用户指定的片段才是闭环段"。
             * 代码和数据表（kFullOpenFix）都留着，需要时把下面这段放开即可。
             *
             * 原意：拉直段是拿一条弦把 120° 折返抹平，真实黑带整条折线都在弦的
             * 同一侧；位图有任何一路有黑就不干预，彻底全白则朝折线那一侧纠。
             *
            if ((map_hybrid()) && (s_seg_open != 0U) &&
                (s_seeing == 0U) && (s_search_dir == 0)) {
                int8_t ofx = map_seg_open_fix(seg);

                if (ofx != 0) {
                    float amp = MAP_OPEN_FIX_AMP;

                    if (s_rev != 0U) {
                        amp = -amp;
                    }
                    steer = (ofx > 0) ? amp : -amp;
                    s_cp_fix = steer;
                }
            }
            */

            /* ---------- 5'''''. 拉直段扫视反转点 → 沿弦位置修正（2026-11-26）----------
             * 用户要求：在 M05/M11/M23 附近识别"左→右→左"这类扫视趋势，
             * 算出趋势反转点，把它当地标来修轨迹。
             * 这里只做【沿弦位置】的重同步 —— 不产生任何转向输出。
             * 反转点用的是两次扫视直线外推求交，所以盲区里也算得出来。 */
            if ((map_hybrid()) && (s_seg_open != 0U) && (photo != 0)) {
                float t_abs = ((float)seg + seg_t) * 50.0f;
                float t_rev;
                uint16_t bms = (s_blind_ms > 255U) ? 255U : s_blind_ms;

                if (map_sweep_step(photo->pos, t_abs, (uint8_t)bms, &t_rev) != 0U) {
                    /* 不管命中与否都记一行：没命中时这两组数说明"算出来的反转点
                     * 到底在哪、离地标差多少"，这正是下一步要标定的东西。 */
                    uint8_t hit = 0U;
                    uint16_t lm_wp = 0U;
                    char rv[48];

                    for (uint8_t i = 0U; i < MAP_SW_LM_N; ++i) {
                        float tl = (float)kSweepLm[i].wp * 50.0f;
                        float dmm = t_rev - tl;

                        if (dmm < 0.0f) {
                            dmm = -dmm;
                        }
                        if ((dmm < MAP_SW_WIN_MM) &&
                            (s_sw_last_rev != (uint8_t)(i + 1U))) {
                            const int16_t *lp = map_pt(kSweepLm[i].wp);

                            s_sw_last_rev = (uint8_t)(i + 1U);
                            hit = 1U;
                            lm_wp = kSweepLm[i].wp;
                            /* 只修沿弦位置：把位姿投影到地标点上，横向不动、
                             * 也不产生任何转向输出（用户要求）。 */
                            s_x = (float)lp[0];
                            s_y = (float)lp[1];
                            s_st.x_mm = s_x;
                            s_st.y_mm = s_y;
                            break;
                        }
                    }
                    (void)Telemetry_Format(rv, sizeof(rv), "SW L=%u R=%.0f HIT=%u W=%u\r\n",
                                   (unsigned)lm_wp, (double)t_rev, (unsigned)hit,
                                   (unsigned)seg);
                    Comm_SendText(rv);
                }
            } else {
                /* 离开拉直段：清掉扫视状态，免得把两段的样本接成一条直线 */
                s_sw_have = 0U;
                s_sw_prev = 0U;
            }

            if (s_search_dir != 0) {
                /* 接管：整个换掉地图的转向（含 yaw 阻尼和光电项）。
                 * 只留一条约束 —— 同向时取两者较大的，免得"地图的弯被搜没了"
                 * （2026-11-25-17:53 WP=107 STF=+6.5 被搜成 +4.0 就是这个问题）。
                 *
                 * ⚠ 2026-11-25 删掉了"反向且地图正在大转弯 → 用地图的方向"那一条：
                 * 实测 19:46 日志 WP=331（L02~L01 环岛内偏内）：
                 *   SD=+1（线在右边，该往外打）但 STF=-4.9 → 被这条规则翻成 -8.0
                 *   → 车被搜着往【内】打，用户看到的正是"偏内却没有向外纠偏"。
                 * 搜索的方向来自最后读到的线在哪边，那是直接观测；地图在环岛里
                 * 只知道平滑线，而平滑线本来就在黑带内侧。反向时以搜索为准。 */
                float amp = (s_search_dir > 0) ? MAP_SEARCH_AMP : -MAP_SEARCH_AMP;
                float sm = (steer < 0.0f) ? -steer : steer;

                if ((steer > 0.0f) == (amp > 0.0f)) {
                    float am = (amp < 0.0f) ? -amp : amp;

                    if (sm > am) {
                        amp = steer;         /* 同向：不许削弱地图的弯 */
                    }
                } else if (sm > MAP_SEARCH_MAP_MIN) {
                    /* 【2026-11-26 恢复】反向、且地图自己正在大转弯 → 用地图方向。
                     * 这条守卫 84b0052 删过一次（为了让 L02 能往外纠），结果
                     * 11-26 20:12 日志 WP=7（M01 进弯）：
                     *   SD=+1（最后看到线在右）→ 搜索给 +8.0，而地图要 -5.7 →
                     *   车被硬打一舵右转，直接跑出赛道。
                     * 现在 L02 那类"偏内要往外纠"由位姿融合负责，
                     * 不再需要搜索去和地图对着干，所以守卫可以恢复。 */
                    amp = (steer > 0.0f) ? MAP_SEARCH_AMP : -MAP_SEARCH_AMP;
                }
                steer = amp;
                s_cp_fix = steer;
            }

            }

            /* ---------- 发车速度斜坡 ----------
             * 没有斜坡时，START 一按目标速度就从 0 跳到 8（计数/10ms），
             * 速度环直接把倾角目标打满，车会突然窜出去失去控制。 */
            if (s_run != 0U) {
                float ramp;
                if (s_run_ms == 0U) {
                    s_run_ms = now_ms;
                }
                float ramp_ms = segmented_mode() ? g_mode3.H3_RAMP : (float)MAP_START_RAMP_MS;
                if (ramp_ms > 0.0f) {
                    ramp = (float)(now_ms - s_run_ms) / ramp_ms;
                    speed *= clampf(ramp, 0.0f, 1.0f);
                }
            }

            /* 差速限幅要用的参考速度：取【降速前】的值。
             * 2026-11-25 实测：车一丢线降速到 0.55×6=3.3，限幅跟着从
             * 10.8 掉到 5.9，转向能力直接减半 —— 于是"丢线→降速→更转不过来
             * →继续丢线"形成死循环，全程 68% 的时间在丢线、71% 的时间在 3.3。
             * 物理上降速只降低偏航角速度、不改变半径，所以转向限幅不该跟着掉：
             * 慢车本来就该允许更大的差速（内轮反转更多、半径更小）。 */
            {
                float steer_ref = speed;

                /* ---------- 丢线：地图接管 + 降速，超 1m 才停 ----------
             * 设计原则（用户明确要求）：光电看不到线不算故障，不能因为
             * 偏了几十厘米就触发保护不跑。预建图就是这时候唯一的先验，
             * 按地图走反而最可能自己回到线上。
             *   <250ms ：正常速度，什么都不做（过十字/断线是常态）
             *   >250ms ：速度在 400ms 内降到 55%，给光电留出重新捕获的时间
             *   >1m   ：推算里程都走了一米还找不到，才停（速度 0，保持平衡）
             * 放在斜率限制【之前】：降速和恢复都要经过斜率，恢复那一拍
             * 不会从 3.3 直接跳回 6，避免速度环一脚踩下去把车前后摔一下。 */
            /* ⚠ 2026-11-25 修：弯道/拉直段里【不执行丢线降速】。
             * 弯道里丢线计时是冻结的（不累加，否则 1m 连续弯会判停车），
             * 但降速这一段原来还在读那个冻结值 —— 只要进弯前丢过 350mm 的线，
             * 整个弯就按 0.55 爬。再乘上 M_CSPD 的 0.55，SP 变成
             *   6.0 × 0.55 × 0.55 = 1.8 counts/10ms ≈ 53mm/s
             * 实测（2026-11-25-13:59，M08 附近 WP=54~65）整段 SP=1.8、LS=350 冻结，
             * 车在 53mm/s 推不动 → 停 → 后仰 → 平衡环反转去接 → 反复倒车
             * （58:52~58:54 连续 18 拍速度环实测为负）。
             * 弯道的降速只由 M_CSPD 给一次，不能叠两次。 */
            if ((map_hybrid()) &&
                (s_seg_open == 0U) && (s_seg_corner == 0U)) {
                if (s_lost_mm >= MAP_LOST_GIVEUP_MM) {
                    speed = 0.0f;
                    steer = 0.0f;
                } else if (s_lost_ms > MAP_LOST_SLOW_MS) {
                    float fall = (float)(s_lost_ms - MAP_LOST_SLOW_MS)
                               / (float)MAP_LOST_FADE_MS;
                    float f = 1.0f - fall;

                    if (f < MAP_LOST_FLOOR) {
                        f = MAP_LOST_FLOOR;
                    }
                    speed *= f;
                }
            }

            /* ---------- 弯道确定性限速（2026-11-25）----------
             * 分区表判为弯道就乘 M_CSPD。原来是靠"弯里丢线→降速"顺带压出来的
             * （实测 SP 恒为 6.0×0.55=3.3），但那是个副作用：光电一旦在弯里
             * 意外看到线，速度就会冒回 6.0，正好在弯心。现在弯道不再累计丢线，
             * 这个系数把降速显式做出来，行为和以前一致但来路清楚。
             * 放在丢线降速之后、斜率限制之前：两者叠加时取更慢的那个。 */
            if (s_seg_open == 0U && s_seg_corner == 0U && segmented_mode() && s_photo_ctrl && photo &&
                       (photo->mask == 4U || Mode3_StraightOffset(photo->mask))) {
                /* Hold the straight speed cap after the sensor returns to center. */
                if (photo->mask != 4U) {
                    s_center_hold_ms = UINT32_MAX;
                } else if (s_center_hold_ms == UINT32_MAX) {
                    s_center_hold_ms = (uint32_t)g_mode3.H3_CTHOLD;
                } else {
                    s_center_hold_ms = dt >= s_center_hold_ms ? 0U : s_center_hold_ms - dt;
                }
                if (s_center_hold_ms) speed *= g_mode3.O3_OFFSPD;
            } else {
                s_center_hold_ms = 0U;
                if (s_seg_corner != 0U) {
                    float cs = map_param(MAP_OFFSET(H3_CSPD));

                    if (segmented_mode() || (cs > 0.0f && cs < 1.0f)) {
                        speed *= cs;
                    }
                }
            }

            /* ---------- 目标速度斜率限制 ----------
             * 加速慢、减速快：按曲率限速要求目标速度在进弯前及时降下来，
             * 而加速太快会让速度环把倾角目标打满、车往前摔。 */
            {
                if (speed > entry_speed_cap) speed = entry_speed_cap;
                float up = segmented_mode() ? g_mode3.H3_UP : MAP_SPEED_SLEW_UP;
                float dn = segmented_mode() ? g_mode3.H3_DN : MAP_SPEED_SLEW_DN;
                if (speed > s_speed_out + up) {
                    speed = s_speed_out + up;
                } else if (speed < s_speed_out - dn) {
                    speed = s_speed_out - dn;
                }
                if (speed < 0.0f) {
                    speed = 0.0f;
                }
                s_speed_out = speed;
            }

            /* ---------- 限幅：差速不能超过参考速度，否则内轮反转 ----------
             * 用降速前的 speed_ref，不是降速后的 speed。 */
            {
                float dif = map_param(MAP_OFFSET(H3_DIF));
                if (dif < 0.5f && !segmented_mode()) dif = 0.5f;

                steer = clampf(steer, -steer_ref * dif, steer_ref * dif);
            }

            s_st.steer = steer;
            s_st.speed = speed;
            s_st.head_int = s_head;
            }
        }
    }
}

float Map_CenterTurnPwm(void)
{
    return s_center_hold_ms && s_center_hold_ms != UINT32_MAX ? g_mode3.H3_CTPWM : 0.0f;
}

const MapStatus *Map_Get(void)
{
    return &s_st;
}
