#include "map_track.h"
#include "param.h"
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
    float a = d;
    int q;
    float r;

    while (a < 0.0f) {
        a += 360.0f;
    }
    while (a >= 360.0f) {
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
#define MAP_DIF_RATIO 1.3f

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
#define MAP_SPEED_SLEW_DN   0.25f

#include "track_path.h"        /* 正式赛道：完整一圈 + 两个环岛 */
#include "track_path_small.h"   /* 80x120 小矩形调试图，TRACK 1 切换 */

typedef struct {
    const char *name;
    const int16_t (*pts)[2];
    uint16_t n;
} MapLoop;

static const MapLoop kLoops[] = {
    /* 完整一圈 = 主环 + 右环岛(J2 进出) + 左环岛(J1 进出)。
     * 单条主环不包含环岛，纯地图模式不会自己拐进去，所以用拼好的这条。 */
    { "full",  kFull,  (uint16_t)(sizeof(kFull)  / sizeof(kFull[0]))  },
    { "left",  kLeft,  (uint16_t)(sizeof(kLeft)  / sizeof(kLeft[0]))  },
    { "right", kRight, (uint16_t)(sizeof(kRight) / sizeof(kRight[0])) },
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

static float map_cpm(void)
{
    return (g_params.map_cpm > 0.1f) ? g_params.map_cpm : 10.0f;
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
    /* 共线（直道）时叉积≈0，直接返回 0，免得除出一个巨大的 κ */
    area2 = ((ax - oax) * (by - oay)) - ((ay - oay) * (bx - oax));
    if (area2 < 0.0f) {
        area2 = -area2;
    }
    if (area2 < 1.0f) {
        return 0.0f;
    }
    /* 外接圆半径 R = a·b·c / (2·面积) = a·b·c / area2，于是 κ = area2/(a·b·c) */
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
    s_st.running = 0U;
    s_run = 0U;
    s_wp_ok = 0U;
    s_pose_ok = 0U;
    s_closed = 0U;
    s_start_seg = 0U;
    s_armed = 0U;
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
    } else {
        map_select_loop(s_x, s_y);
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
    s_last_ms = 0U;

    s_wp_ok = 0U;     /* 位姿被挪走了，上一次的段号不再可信 */
    if (s_n >= 2U) {
        /* 手工下发过路径：优先用它（手工路径没有环绕方向概念，固定正序） */
        s_path = s_pts;
        s_path_n = s_n;
        s_rev = 0U;
        map_update_closed();
    } else {
        /* 否则按位置从内置的三条环线里选最近的一段 */
        map_select_loop(s_x, s_y);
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
        float ds_counts = ((float)enc->speed_l + (float)enc->speed_r) * 0.5f;
        /* 打滑修正：编码器数的是轮子转了多少，不是走了多远。
         * 平衡车在死区附近持续做姿态修正时轮子会空转，推算里程明显偏大
         * （实测"车跑一半、地图已经到底"），用 M_OSCALE 折算。 */
        float ds_mm = (ds_counts / cpm) * g_params.map_oscale;

        s_odo += ds_mm;
        s_cnt += ds_counts;
        s_hd += yaw_dps * ((float)dt * 0.001f);
        s_x += ds_mm * cos_deg(s_hd);
        s_y += ds_mm * sin_deg(s_hd);
    }

    s_st.x_mm = s_x;
    s_st.y_mm = s_y;
    s_st.hd_deg = s_hd;
    s_st.rev = s_rev;
    s_st.odo_mm = s_odo;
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
        float ld = (g_params.map_ld_mm > 10.0f) ? g_params.map_ld_mm : 10.0f;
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
            float scaled = g_params.map_speed * MAP_LD_PER_COUNT;
            if (scaled < ld) {
                ld = scaled;
            }
            if (ld < MAP_LD_MIN_MM) {
                ld = MAP_LD_MIN_MM;
            }
        }
        uint16_t seg = 0U;
        float seg_t = 0.0f;
        float best = 1e18f;
        float cx;
        float cy;
        float dx;
        float dy;
        float dist2;

        /* ① 找最近点。
         * 全局扫描 = (s_path_n-1) 段，kFull 有 343 个点即 342 段，每段十几次
         * 软浮点库调用，72MHz 无 FPU 下约 4ms —— 占掉 10ms 控制周期的四成。
         * 原注释写的"37 段，开销可忽略"是主环只有 37 个点时的结论，早已过期。
         *
         * 车每拍只前进 1~2mm，所以以上一次的段号为中心开 ±MAP_SEARCH_WIN 段
         * 的窗口；只有窗口内的最近点仍然偏得离谱（MPOS 刚把位姿挪走、刚换路径）
         * 才退回全局扫描。结果与全局扫描一致，平时开销降到约 1/14。
         *
         * 闭合路径（见 s_closed）的段号是一个环，窗口要允许跨过 0 / 末尾边界，
         * 否则车一过发车线，窗口就卡在末尾，最近点再也回不到 0 号段。 */
        {
            uint16_t lastseg = (uint16_t)(s_path_n - 2U);   /* 最大段号 */
            uint16_t ring = (uint16_t)(lastseg + 1U);       /* 闭合时的段数 */
            uint8_t windowed = 0U;

            if ((s_wp_ok != 0U) && (s_st.wp <= lastseg)) {
                int16_t base = (int16_t)s_st.wp;
                windowed = 1U;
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
            /* 窗口内没有可信结果：全局扫一遍 */
            if ((windowed == 0U) || (best > (MAP_SEARCH_FAR * MAP_SEARCH_FAR))) {
                best = 1e18f;
                seg = 0U;
                seg_t = 0.0f;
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
            cx = (float)pa[0] + (seg_t * ((float)pb[0] - (float)pa[0]));
            cy = (float)pa[1] + (seg_t * ((float)pb[1] - (float)pa[1]));

            /* ---------- ① 位姿修正（只有混合模式）----------
             * 光电测到的横向偏差 pos 不只是"该往哪打方向"，它同时说明
             * 【地图的位姿错了多少】。这里沿路径法线把位姿拉回真实位置，
             * 否则地图按错误的位姿算前馈，和光电的修正会互相抵消、谁也不认账。
             *
             * pos > 0 = 线在车的右侧 -> 说明车实际在线的【左侧】。
             * 而地图以为车在线上 -> 位姿要往【左】挪回真实位置。
             * 路径左法向 = 切向逆时针转 90 度 = (-ey, ex)。
             * 于是 sigma = +KPOSE * pos，沿左法向平移。 */
            if ((s_st.mode == MAP_HYBRID) && (photo != 0) && (photo->lost == 0U) &&
                (g_params.map_kpose > 0.0f)) {
                float ex = (float)pb[0] - (float)pa[0];
                float ey = (float)pb[1] - (float)pa[1];
                float len = sqrt_f((ex * ex) + (ey * ey));
                if (len > 0.5f) {
                    float nx = -ey / len;          /* 左法向 x */
                    float ny = ex / len;           /* 左法向 y */
                    float sigma = g_params.map_kpose * (float)photo->pos;
                    s_x += nx * sigma;
                    s_y += ny * sigma;
                    s_st.pose_corr = sigma;
                    /* 位姿沿法线挪了，最近点理论上会变一点点。这里不重新搜：
                     * 每拍的修正量只有 KPOSE·pos ≈ 5~10mm，下一拍的窗口搜索
                     * 自然会收敛过去。原来这里"重算"了一遍，但用的还是同一组
                     * seg/seg_t，等于什么都没做 —— 删掉免得误导。 */
                    s_st.x_mm = s_x;
                    s_st.y_mm = s_y;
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
            if ((len > 0.5f) && ((dot / len) < 0.26f)) {   /* cos75° */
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
         * 开链（手工 MAPP 且首尾不重合）：仍然按"到最后一个点附近"判。 */
        if (s_closed != 0U) {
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
            } else if ((s_armed != 0U) && (d <= 1U)) {
                s_st.finished = 1U;
                Map_RunStop();
                return;
            }
        } else if ((seg + 1U) >= (s_path_n - 1U)) {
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
            float speed = g_params.map_speed;
            float v_mm_s;
            float omega;
            float steer;
            float c;
            float sn;
            float left_mm;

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
                float vcap = g_params.map_speed;
                float vmin = g_params.map_speed_min;
                float alat = g_params.map_alat;

                if (alat < 10.0f) {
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
                    if (vcap > g_params.map_speed) {
                        vcap = g_params.map_speed;
                    }
                }
                if (vcap < vmin) {
                    vcap = vmin;
                }
                speed = vcap;
                s_st.kappa_path = kp;
            }

            /* ---------- 4/5. 角速度 → 左右轮速差 → 目标速差 ---------- */
            v_mm_s = speed * 100.0f / map_cpm();
            omega = v_mm_s * kappa;                        /* rad/s，逆时针为正 */
            /* 符号（2026-11-23 用小图实车日志重新核对，推翻 11-22 的结论）：
             * steer 是左右轮目标速差，steer > 0 = 左轮更快 = 车头右转（顺时针）。
             * 日志同一帧：TUR=+43.5、PL=-76/PR=-32（左轮更快）时 GZ=-175 度/秒（顺时针）；
             * STEER=-4 时 HD 在增加（逆时针）。可见 GZ>0 逆时针、steer>0 右转，
             * 与 line_track 的 pos>0（线在右）、steer>0、右转一致。
             * ω>0 是左转，所以 steer 取负。11-22 的「steer>0 是左转」会让前馈和
             * 偏航阻尼同时变成正反馈。 */
            steer = -omega * g_params.map_track_mm * map_cpm() * 0.01f;
            steer *= g_params.map_kff;
            s_st.steer_ff = steer;              /* 纯跟踪前馈 */
            s_st.steer_pos = 0.0f;

            /* ---------- 5'. 偏航阻尼 ----------
             * 纯跟踪本身没有阻尼项：横向偏差一变就满舵，车必然左右振荡。
             * 光电模式靠 PY = Kd_yaw*GZ 抑制，地图这一路原来缺这一项。 */
            steer += g_params.map_kyaw * yaw_dps;   /* GZ>0 逆时针，出右转指令抵抗 */

            /* ---------- 6. 可选的五路光电横向修正 ---------- */
            if ((s_st.mode == MAP_HYBRID) && (photo != 0) && (photo->lost == 0U)) {
                s_st.steer_pos = g_params.map_kpos * (float)photo->pos;
                steer += s_st.steer_pos;
            }

            /* ---------- 发车速度斜坡 ----------
             * 没有斜坡时，START 一按目标速度就从 0 跳到 8（计数/10ms），
             * 速度环直接把倾角目标打满，车会突然窜出去失去控制。 */
            if (s_run != 0U) {
                float ramp;
                if (s_run_ms == 0U) {
                    s_run_ms = now_ms;
                }
                ramp = (float)(now_ms - s_run_ms) / (float)MAP_START_RAMP_MS;
                speed *= clampf(ramp, 0.0f, 1.0f);
            }

            /* ---------- 目标速度斜率限制 ----------
             * 加速慢、减速快：按曲率限速要求目标速度在进弯前及时降下来，
             * 而加速太快会让速度环把倾角目标打满、车往前摔。 */
            {
                float up = MAP_SPEED_SLEW_UP;
                float dn = MAP_SPEED_SLEW_DN;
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

            /* ---------- 限幅：差速不能超过平均速度，否则内轮反转 ---------- */
            steer = clampf(steer, -speed * MAP_DIF_RATIO, speed * MAP_DIF_RATIO);

            s_st.steer = steer;
            s_st.speed = speed;
        }
    }
}

const MapStatus *Map_Get(void)
{
    return &s_st;
}
