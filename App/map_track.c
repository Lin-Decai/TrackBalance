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
 * 符号：ω > 0 是逆时针（左转），而 steer > 0 是右转，所以第 5 步有一个负号。
 *       ⚠ 这个负号必须实车验证：如果车往反方向打，把它去掉。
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


#define MAP_FINISH_MM 60.0f    /* 距终点这么近就认为走完了 */
#define MAP_DIF_RATIO 0.8f     /* 差速 / 平均速度 上限，保证内轮不反转 */

typedef struct {
    int16_t x;
    int16_t y;
} MapPt;

static MapPt    s_pts[MAP_MAX_PTS];
static uint16_t s_n;
static MapStatus s_st;
static uint32_t s_last_ms;

/* 位姿（单位 mm / 度），航向逆时针为正 */
static float s_x;
static float s_y;
static float s_hd;
static float s_odo;
static float s_cnt;      /* 原始计数累计，标定用 */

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

static float map_cpm(void)
{
    return (g_params.map_cpm > 0.1f) ? g_params.map_cpm : 10.0f;
}

void Map_Init(void)
{
    memset(&s_st, 0, sizeof(s_st));
    s_n = 0U;
    s_last_ms = 0U;
    s_x = 0.0f;
    s_y = 0.0f;
    s_hd = 0.0f;
    s_odo = 0.0f;
    s_cnt = 0.0f;
    s_st.mode = MAP_OFF;
}

void Map_SetMode(MapMode m)
{
    if (m == MAP_OFF) {
        s_st.mode = MAP_OFF;
        s_st.steer = 0.0f;
        s_st.speed = 0.0f;
        return;
    }
    /* 切进地图模式：位姿从上一帧继续，但里程清零便于诊断 */
    s_st.mode = (uint8_t)m;
    s_st.finished = 0U;
    s_st.wp = 0U;
    s_st.ready = (s_n >= 2U) ? 1U : 0U;
    s_last_ms = 0U;          /* 下一拍重新对齐时间基准，避免一次大 dt */
}

MapMode Map_GetMode(void)
{
    return (MapMode)s_st.mode;
}

void Map_ClearPath(void)
{
    s_n = 0U;
    s_st.total = 0U;
    s_st.wp = 0U;
    s_st.ready = 0U;
    s_st.finished = 0U;
}

uint8_t Map_AddPoint(int16_t x_mm, int16_t y_mm)
{
    if (s_n >= MAP_MAX_PTS) {
        return 0U;
    }
    s_pts[s_n].x = x_mm;
    s_pts[s_n].y = y_mm;
    ++s_n;
    s_st.total = s_n;
    s_st.ready = (s_n >= 2U) ? 1U : 0U;
    return 1U;
}

void Map_SetPose(int16_t x_mm, int16_t y_mm, float hd_deg)
{
    s_x = (float)x_mm;
    s_y = (float)y_mm;
    s_hd = hd_deg;
    s_odo = 0.0f;
    s_st.wp = 0U;
    s_st.finished = 0U;
    s_st.ready = (s_n >= 2U) ? 1U : 0U;
    s_last_ms = 0U;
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
        float ds_mm = ds_counts / cpm;

        s_odo += ds_mm;
        s_cnt += ds_counts;
        s_hd += yaw_dps * ((float)dt * 0.001f);
        s_x += ds_mm * cos_deg(s_hd);
        s_y += ds_mm * sin_deg(s_hd);
    }

    s_st.x_mm = s_x;
    s_st.y_mm = s_y;
    s_st.hd_deg = s_hd;
    s_st.odo_mm = s_odo;
    s_st.steer = 0.0f;
    s_st.speed = 0.0f;
    s_st.kappa = 0.0f;

    if (s_st.mode == MAP_OFF || s_n < 2U) {
        return;
    }
    if (s_st.finished != 0U) {
        return;
    }

    /* ---------- 2. 找前视点 ---------- */
    {
        float ld = (g_params.map_ld_mm > 10.0f) ? g_params.map_ld_mm : 10.0f;
        uint16_t i = s_st.wp;
        float dx;
        float dy;
        float dist2;

        while (i + 1U < s_n) {
            dx = (float)s_pts[i].x - s_x;
            dy = (float)s_pts[i].y - s_y;
            if ((dx * dx) + (dy * dy) >= (ld * ld)) {
                break;
            }
            ++i;
        }
        s_st.wp = i;

        dx = (float)s_pts[i].x - s_x;
        dy = (float)s_pts[i].y - s_y;
        dist2 = (dx * dx) + (dy * dy);

        /* ---------- 终点判定 ---------- */
        if ((i + 1U >= s_n) && (dist2 < (MAP_FINISH_MM * MAP_FINISH_MM))) {
            s_st.finished = 1U;
            return;
        }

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
            s_st.kappa = kappa;

            /* ---------- 7'. 先按曲率减速（下面算 v 要用到）---------- */
            {
                float ak = (kappa < 0.0f) ? -kappa : kappa;
                float r = (ak > 1e-5f) ? (1.0f / ak) : 1e6f;
                speed *= clampf(r / 350.0f, 0.45f, 1.0f);
            }

            /* ---------- 4/5. 角速度 → 左右轮速差 → 目标速差 ---------- */
            v_mm_s = speed * 100.0f / map_cpm();
            omega = v_mm_s * kappa;                        /* rad/s，逆时针为正 */
            steer = -omega * g_params.map_track_mm * map_cpm() * 0.01f;
            steer *= g_params.map_kff;

            /* ---------- 6. 可选的五路光电横向修正 ---------- */
            if ((s_st.mode == MAP_HYBRID) && (photo != 0) && (photo->lost == 0U)) {
                steer += g_params.map_kpos * (float)photo->pos;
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
