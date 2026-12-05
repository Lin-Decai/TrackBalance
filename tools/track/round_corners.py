#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把预建图中心线的尖角改成圆角，生成两份产物：

  1. BalanceCar/App/tracking/map/data/track_path.h 固件内置路径表（mm，int16，只有大赛道）
  2. tools/BluetoothConsole/adapters/track.mjs   上位机赛道图：大赛道 + 调试小赛道

用法（在 BalanceCar 目录）：
    python tools/track/round_corners.py
    python tools/track/round_corners.py --sigma 100 --spacing 50

为什么需要圆角化：
    实车最小转弯半径 = 轮距 / 差速限幅比 = 195 / 0.8 = 244mm。
    track.json 是点选得到的折线，节点间距 200~1400mm、转角 40~90 度，
    顶点处曲率是无穷大 —— pure-pursuit 在这些点上曲率恒饱和，车必然切内道。

算法：密采样 + 高斯平滑（不是几何切角）
    早期用"顶点做圆角弧"的做法，在锯齿段（相邻拐角只隔 200~250mm）会切出
    30mm 半径的小碎弧、还会和相邻弧端点重合产生重复点，实测最大曲率
    反而到 33 /m。改成先按 20mm 密采样、再用 1/4-1/2-1/4 卷积迭代平滑：
    直道经平滑不变形，拐角自然变成半径约等于 sigma 的圆弧，也不会出现
    短于间距的碎段。
"""
import argparse
import io
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
BALANCE = os.path.dirname(os.path.dirname(HERE))
TRACK_JSON = os.path.join(HERE, "track.json")
SMALL_JSON = os.path.join(HERE, "track_small.json")
C_HEADER = os.path.join(BALANCE, "App", "tracking", "map", "data", "track_path.h")
JS_TRACK = os.path.join(BALANCE, "tools", "BluetoothConsole", "adapters", "track.mjs")

IDS = [("main", "kMain"), ("left", "kLeft"), ("right", "kRight")]


def resample_closed(core, step):
    """闭合折线按固定弧长重新采样；返回不含重复尾点的点列。"""
    pts = list(core) + [core[0]]
    total = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                for i in range(len(pts) - 1))
    count = max(8, int(round(total / step)))
    out = []
    seg = 0
    seg_start = 0.0
    seg_len = math.hypot(pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
    for k in range(count):
        target = total * k / count
        while seg + 1 < len(pts) - 1 and seg_start + seg_len < target:
            seg_start += seg_len
            seg += 1
            seg_len = math.hypot(pts[seg + 1][0] - pts[seg][0], pts[seg + 1][1] - pts[seg][1])
        f = 0.0 if seg_len < 1e-9 else (target - seg_start) / seg_len
        f = min(1.0, max(0.0, f))
        out.append((pts[seg][0] + f * (pts[seg + 1][0] - pts[seg][0]),
                    pts[seg][1] + f * (pts[seg + 1][1] - pts[seg][1])))
    return out


def smooth_closed(pts, iterations, pinned):
    """1/4-1/2-1/4 卷积，闭环。直道不变形，拐角被抹成圆弧。

    pinned 里的下标在每一轮都保持原值 —— 用来钉住 J1/J2 这类环岛交点，
    否则平滑会把交点一起抹圆，环岛看起来就和主线脱节了。"""
    n = len(pts)
    cur = list(pts)
    for _ in range(iterations):
        nxt = []
        for i in range(n):
            if i in pinned:
                nxt.append(cur[i])
                continue
            a = cur[(i - 1) % n]
            b = cur[i]
            c = cur[(i + 1) % n]
            nxt.append((0.25 * a[0] + 0.5 * b[0] + 0.25 * c[0],
                        0.25 * a[1] + 0.5 * b[1] + 0.25 * c[1]))
        cur = nxt
    return cur


def polyline_length(points):
    return sum(math.hypot(points[i + 1][0] - points[i][0],
                          points[i + 1][1] - points[i][1])
               for i in range(len(points) - 1))


def build_loop(core, sigma, spacing, pins):
    dense = resample_closed(core, 20.0)
    pinned = set()
    for pin in pins:
        best = min(range(len(dense)),
                   key=lambda i: math.hypot(dense[i][0] - pin[0], dense[i][1] - pin[1]))
        # 只钉「本环真的经过」的交点：离最近的密采样点超过一个采样步长，
        # 说明这个交点不在本环上，钉住只会在环上戳出一个转不过去的尖角。
        if math.hypot(dense[best][0] - pin[0], dense[best][1] - pin[1]) <= 20.0:
            pinned.add(best)
    # sigma 与迭代次数的关系：1/4-1/2-1/4 卷积 n 次 ≈ 方差 n/2 个采样格
    iterations = max(1, int(round(2.0 * (sigma / 20.0) ** 2)))
    smoothed = smooth_closed(dense, iterations, pinned)
    pts = resample_closed(smoothed, spacing)
    return list(pts) + [pts[0]]


def apply_straight_sections(nodes, order, sections):
    """把 [起点, 终点] 之间的中间节点投影到弦上 —— 这段在路径里就变成直线。

    用途（2026-11-25）：M03~M07 / M09~M14 / M20~M25 是连续 120° 折返，
    本车（轮距 195mm、实际最小半径 ~300mm）在这些地方根本压不住线，
    而且一进就丢线。用户决定这几段直接开环跑直线，不再尝试循迹。
    只改"喂给固件的路径"，track.json 里的真实节点坐标一个都不动。
    """
    chords = []
    for a, b in sections:
        if a not in order or b not in order:
            print("  警告：直线段端点 %s/%s 不在主环节点里，跳过" % (a, b))
            continue
        ia, ib = order.index(a), order.index(b)
        if ia > ib:
            ia, ib = ib, ia
            a, b = b, a
        ax, ay = nodes[a][0] * 1000.0, nodes[a][1] * 1000.0
        bx, by = nodes[b][0] * 1000.0, nodes[b][1] * 1000.0
        ex, ey = bx - ax, by - ay
        den = ex * ex + ey * ey
        if den < 1.0:
            continue
        for k in range(ia + 1, ib):
            nm = order[k]
            px, py = nodes[nm][0] * 1000.0, nodes[nm][1] * 1000.0
            t = (((px - ax) * ex) + ((py - ay) * ey)) / den
            t = min(1.0, max(0.0, t))
            nodes[nm] = [(ax + (t * ex)) / 1000.0, (ay + (t * ey)) / 1000.0]
        chords.append(((ax, ay), (bx, by)))
        print("  拉直 %s -> %s：%d 个中间节点投影到弦上，弦长 %.0fmm"
              % (a, b, ib - ia - 1, math.hypot(ex, ey)))
    return chords


def build_open_fix(nodes_now, nodes_true, order, sections, full_pts, tol=30.0):
    """拉直段里【全白 00000】时的纠偏方向：朝折线（真实黑带）那一侧。

    物理依据（用户 2026-11-25）：
      拉直段是拿一条弦把 120° 折返抹平，真实黑带是歪的、整条折线都在弦的
      同一侧。车跑准了才会依次经过那几个 90° 节点（M05/M11/M21/M23）；
      只有偏向折线那一侧才看得到线，看不到线就说明车在弦的另一侧 ——
      所以要朝折线侧纠。折线相对弦的横向偏移符号就能直接给出这个方向。

      逆时针行驶时：折线在左 → 左打（steer < 0）。
    返回与 full_pts 同长的 int 列表：0 不纠 / -1 左 / +1 右。"""
    fix = [0] * len(full_pts)
    for a, b in sections:
        if (a not in order) or (b not in order):
            continue
        if (a not in nodes_true) or (b not in nodes_true):
            continue
        ia, ib = order.index(a), order.index(b)
        if ia > ib:
            ia, ib, a, b = ib, ia, b, a
        # 弦的端点必须用【当前的】节点（M09/M20 被角点替换过），
        # 中间节点则用【真实】坐标 —— 那才是折线（黑带）真正的位置。
        ax, ay = nodes_now[a][0] * 1000.0, nodes_now[a][1] * 1000.0
        bx, by = nodes_now[b][0] * 1000.0, nodes_now[b][1] * 1000.0
        ex, ey = bx - ax, by - ay
        L = math.hypot(ex, ey)
        if L < 1.0:
            continue
        lx, ly = -ey / L, ex / L            # 行驶方向的左法向
        s = 0.0
        cnt = 0
        for k in range(ia + 1, ib):
            nm = order[k]
            if nm not in nodes_true:
                continue
            px, py = nodes_true[nm][0] * 1000.0, nodes_true[nm][1] * 1000.0
            s += ((px - ax) * lx) + ((py - ay) * ly)
            cnt += 1
        if cnt == 0:
            continue
        s /= float(cnt)
        if abs(s) < 5.0:
            print("  拉直段 %s->%s：折线偏移只有 %.1fmm，方向不明确，不纠"
                  % (a, b, s))
            continue
        d = -1 if s > 0 else 1              # 折线在左 → 左打
        for i, (x, y) in enumerate(full_pts):
            t = (((x - ax) * ex) + ((y - ay) * ey)) / (L * L)
            if (t < -0.03) or (t > 1.03):
                continue
            t = min(1.0, max(0.0, t))
            if math.hypot(x - (ax + (t * ex)), y - (ay + (t * ey))) < tol:
                fix[i] = d
        print("  拉直段 %s->%s：折线平均偏移 %+.1fmm → 全白时%s纠"
              % (a, b, s, "向左" if d < 0 else "向右"))
    return fix


def mark_open_points(points, chords, tol=30.0):
    """标出落在"拉直段"上的采样点。这些点固件里要当【纯开环】处理：
    光电不参与转向 —— 车是直着开过去的，会横穿好几道黑带，让光电乱纠反而更糟。"""
    flags = []
    for x, y in points:
        hit = 0
        for (ax, ay), (bx, by) in chords:
            ex, ey = bx - ax, by - ay
            den = ex * ex + ey * ey
            if den < 1e-9:
                continue
            t = (((x - ax) * ex) + ((y - ay) * ey)) / den
            if t < -0.03 or t > 1.03:
                continue
            t = min(1.0, max(0.0, t))
            if math.hypot(x - (ax + (t * ex)), y - (ay + (t * ey))) < tol:
                hit = 1
                break
        flags.append(hit)
    return flags


def arc_table(points):
    """闭合折线的累计弧长表，cum[i] 是到第 i 点的弧长，cum[-1] 是全长。"""
    cum = [0.0]
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i + 1) % n]
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return cum


def point_at(points, cum, s):
    """沿折线走弧长 s 处的坐标（超出全长自动绕回）。"""
    total = cum[-1]
    s %= total
    lo, hi = 0, len(cum) - 1
    while lo < hi - 1:
        mid = (lo + hi) // 2
        if cum[mid] <= s:
            lo = mid
        else:
            hi = mid
    seg = cum[lo + 1] - cum[lo]
    f = 0.0 if seg < 1e-9 else (s - cum[lo]) / seg
    a = points[lo]
    b = points[(lo + 1) % len(points)]
    return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))


def classify_zones(points, k_thresh=0.0010, margin_mm=80.0, min_straight_mm=250.0):
    """按路径曲率把采样点分成 0=直道 / 1=弯道。

    曲率算法与固件 map_path_kappa 一致：从当前点沿路径量 150mm 与 300mm，
    两段弦的转角差 / 弧长。这样"生成器判弯"和"固件判弯"用的是同一把尺子。

    为什么要在生成器里离线分类，而不是固件里在线比阈值：
      ① 阈值一改就要重烧，而且弯道边界会随位姿抖动来回跳，
         光电一会儿开一会儿关，比一直关着更糟；
      ② 预建图本来就知道每一段是什么形状，没道理让固件去猜；
      ③ 在线判弯用的是【前视】曲率，进弯前就关、出弯后才开，
         起停点固定不了；查表则是每个采样点一个确定答案。

    参数：
      k_thresh        曲率门限 /mm。直道实测 ≤0.0007，弯道 ≥0.0015，取 0.0010。
      margin_mm       弯道标记向两侧各扩多少毫米。光电板在车底，等它看到弯
                      已经晚了，所以宁可早关、晚开。
      min_straight_mm 扩张之后短于这个长度的"直道"直接并进弯道。
                      太短的闭环窗口只有几拍，光电刚锁上线就被关掉，
                      反而会打进一记满舵。
    """
    n = len(points)
    cum = arc_table(points)
    win = 150.0

    def kappa(i):
        s = cum[i]
        a = point_at(points, cum, s)
        b = point_at(points, cum, s + win)
        c = point_at(points, cum, s + 2 * win)
        d1 = math.atan2(b[1] - a[1], b[0] - a[0])
        d2 = math.atan2(c[1] - b[1], c[0] - b[0])
        return abs(((d2 - d1 + math.pi) % (2 * math.pi)) - math.pi) / win

    zone = [1 if kappa(i) > k_thresh else 0 for i in range(n)]

    # 沿弧长向两侧扩张（不是按点数 —— 采样间距不均匀）
    if margin_mm > 0:
        dist = [0.0 if zone[i] else 1e9 for i in range(n)]
        for i in range(1, n):
            step = cum[i + 1] - cum[i]
            dist[i] = min(dist[i], dist[i - 1] + step)
        for i in range(n - 2, -1, -1):
            step = cum[i + 1] - cum[i]
            dist[i] = min(dist[i], dist[i + 1] + step)
        zone = [1 if dist[i] <= margin_mm else 0 for i in range(n)]

    # 合并过短的直道段
    if min_straight_mm > 0:
        i = 0
        while i < n:
            if zone[i] == 0:
                j = i
                while j < n and zone[j] == 0:
                    j += 1
                if (cum[j] - cum[i]) < min_straight_mm:
                    for k in range(i, j):
                        zone[k] = 1
                i = j
            else:
                i += 1
    return zone


def turn_angle(nodes, prev_name, name, next_name):
    """三个节点处的转角，度，逆时针为正。用【真实节点坐标】算 ——
    拉直段把中间节点投影到弦上之后，角度就没了，必须用 nodes_true。"""
    ax, ay = nodes[prev_name]
    bx, by = nodes[name]
    cx, cy = nodes[next_name]
    d1 = math.atan2(by - ay, bx - ax)
    d2 = math.atan2(cy - by, cx - bx)
    return math.degrees(((d2 - d1 + math.pi) % (2 * math.pi)) - math.pi)


def build_checkpoints(smoothed, raw_core, full_pts, max_dev=6.0, min_gap=150.0,
                      exclude_xy=(), exclude_r=60.0):
    """生成【相切点】表：黑带（原始折线）与平滑线（kFull）贴在一起的采样点。

    环岛的原始黑带是折线，固件跑的是平滑后的曲线 —— 两者只在每条边的
    中段重合，靠近顶点的地方平滑线是往里切的。重合的那几个点就是
    "相切点"：车跑到这里时，只要循迹正常，五路光电就应该报 00100。
    所以它们是天然的检查站，用来判断"这段弯到底跑没跑住"。

    做法：算每个平滑采样点到原始折线的垂直距离，取距离的极小值
    （< max_dev），再按 min_gap 去重。

    ⚠ 2026-11-26 用户指出：**J1 / J2 是路口，不是相切点**。
    它们是被人为 `pins` 钉住的交点（防止环岛与主线脱开），平滑线必然
    正好穿过原始节点 → 距离恒为 0 → 一定满足"极小值 < max_dev"，
    于是被误判成"最完美的相切点"。后果是 seg=0（J1）的 ±8 段窗口
    把 WP 0~8（含 M01 进弯）也圈进了纠偏区，搜索在那里被允许启动。
    所以这里用 exclude_xy 把路口半径 exclude_r 以内的点全部排除。"""
    def seg_dist(px, py, ax, ay, bx, by):
        ex, ey = bx - ax, by - ay
        den = ex * ex + ey * ey
        t = 0.0 if den < 1e-9 else max(0.0, min(1.0, (((px - ax) * ex) + ((py - ay) * ey)) / den))
        return math.hypot(px - (ax + (t * ex)), py - (ay + (t * ey)))

    pts = list(raw_core)
    if pts[0] != pts[-1]:
        pts.append(pts[0])

    dist = []
    for x, y in smoothed:
        best = 1e18
        for i in range(len(pts) - 1):
            d = seg_dist(x, y, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
            if d < best:
                best = d
        dist.append(best)

    n = len(smoothed)
    cand = []
    skipped = 0
    for i in range(n):
        cx, cy = smoothed[i]
        if any(math.hypot(cx - ox, cy - oy) < exclude_r for ox, oy in exclude_xy):
            skipped += 1
            continue
        d0 = dist[(i - 1) % n]
        d1 = dist[i]
        d2 = dist[(i + 1) % n]
        if (d1 <= d0) and (d1 <= d2) and (d1 < max_dev):
            cand.append(i)
    if skipped:
        print("    相切点排除路口附近的采样点 %d 个" % skipped)

    # 按弧长去重：同一段贴合区只留一个点
    out = []
    for i in cand:
        x, y = smoothed[i]
        if all(math.hypot(x - ox, y - oy) >= min_gap for ox, oy in out):
            out.append((x, y))

    # 吸附到 kFull，固件按段号索引；同时算出"往黑带那边打"的转向符号。
    # 平滑线在顶点处是往弯心切的，所以黑带几乎总在平滑线的【外侧】。
    # sgn = +1 表示要 steer > 0（右打）才朝黑带靠，-1 反之。
    snapped = []
    for x, y in out:
        best = min(range(len(full_pts)),
                   key=lambda j: (full_pts[j][0] - x) ** 2 + (full_pts[j][1] - y) ** 2)
        bx, by = full_pts[best]
        rbest = 1e18
        rx = ry = 0.0
        for i in range(len(pts) - 1):
            ax_, ay_ = pts[i]
            bx_, by_ = pts[i + 1]
            ex, ey = bx_ - ax_, by_ - ay_
            den = ex * ex + ey * ey
            t = 0.0 if den < 1e-9 else max(0.0, min(1.0, (((bx - ax_) * ex) + ((by - ay_) * ey)) / den))
            px_, py_ = ax_ + (t * ex), ay_ + (t * ey)
            d = (bx - px_) ** 2 + (by - py_) ** 2
            if d < rbest:
                rbest, rx, ry = d, px_, py_
        nxt = full_pts[(best + 1) % len(full_pts)]
        tx_, ty_ = nxt[0] - bx, nxt[1] - by
        left = (-ty_) * (rx - bx) + tx_ * (ry - by)
        sgn = -1 if left > 0 else 1
        snapped.append((int(round(bx)), int(round(by)), best, sgn))
    return snapped


# 光电辅助区（2026-11-25 用户逐段指定）：
#   这些区段里允许光电参与（按偏差成比例修正 + 全白时按上下文找线），
#   其余路段一律保持纯预建图开环。
#   第三种取值：start/end = 靠 A/B 那半段，mid = 中间一段，at = 以该节点为中心 ±N。
# 每一段用 A->B 两个节点 + 取法描述。取法（2026-11-25 用户逐段指定）：
#   start    A → A/B 中点
#   end      A/B 中点 → B
#   mid      两侧各让 20%，取中间 60%
#   q1end    A/B 四分之一点 → B
#   start2_3 A → A/B 三分之二点
ASSIST_REGIONS = [
    ("M02", "M03", "end"),      # M02->M03：中点到 M03
    ("M07", "M08", "start"),    # M07->M08：M07 到中点
    ("M08", "M09", "q1end"),    # M08->M09：靠近 M08 的四分之一点到 M09
    ("M13", "M14", "start2_3"), # M13->M14：M13 到靠近 M14 的三分之一点
    ("M14", "M15", "mid"),
    ("M15", "M16", "mid"),
    ("M16", "M17", "mid"),
    ("M17", "M18", "mid"),
    ("M18", "M19", "mid"),
    ("M19", "M20", "end"),     # M19->M20 下段
    ("M25", "M26", "mid"),
    ("M26", "M27", "mid"),
    ("M27", "M28", "mid"),
    ("M29", None, "at"),       # M28->M29 / M29->M30 的切点
    # 2026-11-25 第三轮：用户改成"整条腿的大半段"
    ("M30", "J2", "q1end"),    # M30->J2：靠近 M30 的四分之一点 → J2
    ("J2", "M32", "start3_4"), # J2->M32：J2 → 靠近 M32 的四分之一点
    ("M33", None, "at"),       # M32->M33 / M33->M34 的切点
    # 2026-11-25 第二轮：环岛进出口四段（用户指定中点到节点）
    ("M35", "J1", "end"),      # M35->J1：中点到 J1
    ("J1", "L05", "start"),    # J1->L05：J1 到中点
    ("L01", "J1", "mid"),      # L01->J1 中间段（环岛出口）
    ("J1", "M01", "mid"),      # J1->M01 中间段
]
ASSIST_AT_HALF = 4        # "at" 型：节点两侧各多少段（1 段约 50mm）
ASSIST_MID_FRAC = 0.20    # "mid" 型：两侧各让出 20%，取中间 60%


def _nearest_index(full_pts, x, y):
    return min(range(len(full_pts)),
               key=lambda k: (full_pts[k][0] - x) ** 2 + (full_pts[k][1] - y) ** 2)


def _occurrences(full_pts, x, y, tol=45.0):
    """该坐标在路径上出现的所有下标。J1/J2 是环岛交点，会出现 2~3 次。"""
    out = [k for k in range(len(full_pts))
           if (full_pts[k][0] - x) ** 2 + (full_pts[k][1] - y) ** 2 <= tol * tol]
    return out or [_nearest_index(full_pts, x, y)]


def _leg_indices(full_pts, a_xy, b_xy):
    """取 A->B 这一"条腿"的首尾下标：在 A 的所有出现位置里，
    挑一个往前最先能走到 B 的，保证不会跨到环岛的另一条腿上。"""
    n = len(full_pts)
    best = None
    for ia in _occurrences(full_pts, a_xy[0], a_xy[1]):
        for ib in _occurrences(full_pts, b_xy[0], b_xy[1]):
            span = (ib - ia) % n
            if span == 0:
                continue
            if (best is None) or (span < best[0]):
                best = (span, ia, ib)
    if best is None:
        return None
    return best[1], best[2]


def build_assist(nodes, full_pts):
    """按 ASSIST_REGIONS 生成逐点的光电辅助标记（1 = 光电参与，0 = 纯开环）。"""
    flags = [0] * len(full_pts)
    n = len(full_pts)
    for a, b, how in ASSIST_REGIONS:
        if a not in nodes:
            print("  [warn] 辅助区节点缺失: %s" % a)
            continue
        ia = _nearest_index(full_pts, nodes[a][0] * 1000.0, nodes[a][1] * 1000.0)
        if b is None:
            lo = ia - ASSIST_AT_HALF
            hi = ia + ASSIST_AT_HALF
        else:
            if b not in nodes:
                print("  [warn] 辅助区节点缺失: %s" % b)
                continue
            leg = _leg_indices(full_pts,
                               (nodes[a][0] * 1000.0, nodes[a][1] * 1000.0),
                               (nodes[b][0] * 1000.0, nodes[b][1] * 1000.0))
            if leg is None:
                print("  [warn] 辅助区找不到腿: %s->%s" % (a, b))
                continue
            ia, ib = leg
            span = ib - ia
            if how == "start":                   # A → 中点
                lo, hi = ia, ia + span // 2
            elif how == "end":                   # 中点 → B
                lo, hi = ia + span // 2, ib
            elif how == "q1end":                 # 四分之一点 → B
                lo, hi = ia + span // 4, ib
            elif how == "start2_3":              # A → 三分之二点
                lo, hi = ia, ia + int(span * 2.0 / 3.0)
            elif how == "start3_4":              # A → 四分之三点
                lo, hi = ia, ia + int(span * 3.0 / 4.0)
            else:                                # mid：两侧各让 20%
                lo = ia + int(span * ASSIST_MID_FRAC)
                hi = ib - int(span * ASSIST_MID_FRAC)
        for k in range(lo, hi + 1):
            flags[k % n] = 1
    return flags


def build_landmarks(nodes, nodes_true, data, full_pts):
    """生成地标表 [(x, y, kind), ...]，坐标吸附到 kFull 上的最近采样点。

    kind:
      1  十字（J1）             —— 4~5 路全压
      2  Y 口（J2）             —— 两段线、中间有洞
      3  120° 折返的横穿点      —— 拉直段上的中间节点，车是直着穿过去的
      4  直角 / 急弯            —— 其余 |转角| ≥ 85° 的节点

    为什么 120° 和直角要分开：光电在两个形状下"看到的样子"不一样。
    折返是几乎对着原路回来，五路板只压得到 1~2 路；直角是斜着横切，
    能压到 2~3 路并且压在外侧。分开之后，特征和地标可以互相验证 ——
    在直角处看到 01100 不算数，在折返处看到 11100 也不算数。

    坐标吸附：地标必须是 kFull 上的采样点，否则固件"20mm 内找得到"
    这一步会失败（见 map_landmark_fix）。"""
    def attach(x, y):
        best = min(range(len(full_pts)),
                   key=lambda k: (full_pts[k][0] - x) ** 2 + (full_pts[k][1] - y) ** 2)
        return (int(round(full_pts[best][0])), int(round(full_pts[best][1])))

    # 拉直段的"中间节点"= 车直着横穿的那些折返点
    fold = set()
    for a, b in data.get("straight_sections", []):
        order = data["loops"][0]["nodes"]
        ia, ib = order.index(a), order.index(b)
        if ia > ib:
            ia, ib = ib, ia
        for k in range(ia + 1, ib):
            fold.add(order[k])

    out = []
    seen = set()

    def add(name, kind):
        x, y = nodes[name][0] * 1000.0, nodes[name][1] * 1000.0
        sx, sy = attach(x, y)
        key = (sx, sy, kind)
        if key in seen:
            return
        seen.add(key)
        out.append((sx, sy, kind))

    junctions = data.get("junction_nodes", [])
    kind_of_junction = {junctions[i]: i + 1 for i in range(len(junctions))}

    for lp in data["loops"]:
        order = lp["nodes"]
        if len(order) < 3:
            continue
        for i, nm in enumerate(order):
            if nm in kind_of_junction:
                add(nm, kind_of_junction[nm])
                continue
            if nm in fold:
                # 2026-11-28 按 md 第 10 节的 Flash 预算：kind=3（拉直段折返横穿点）
                # 不再导出。拉直段的沿弦重同步现在由固件的"扫视反转点"检测负责
                # （kSweepLm + SW 行），这 11 条地标是重复的，省 66 字节。
                continue
            ang = turn_angle(nodes_true, order[i - 1], nm, order[(i + 1) % len(order)])
            if abs(ang) >= 85.0:
                add(nm, 4)
    return out


def emit_c_header(loops, prefix=""):
    out = ["/* 由 tools/track/round_corners.py 自动生成，不要手改。",
           " * 源数据 tools/track/track.json，单位 mm。尖角已平滑成圆弧，",
           " * 原因见脚本头注释：原始折线在顶点处曲率无穷大，本车过不去。 */",
           "#ifndef TRACK_PATH_" + (prefix or "MAIN") + "_H",
           "#define TRACK_PATH_" + (prefix or "MAIN") + "_H",
           "",
           "#include <stdint.h>",
           ""]
    for lp in loops:
        # 2026-11-27 按 md 第 10 节的 Flash 预算：单条环岛路径（kLeft/kRight）
        # 不再导出，省 2x682 字节给诊断/功能腾地方。固件只用拼好的 kFull。
        if lp.get("id") in ("left", "right"):
            continue
        pts = lp["points"]
        out.append("/* loop %s: %d pts (closed), length %.3f m */" %
                   (lp["label"], len(pts), polyline_length(pts) / 1000.0))
        out.append("static const int16_t %s%s[%d][2] = {" % (prefix, lp["c_name"], len(pts)))
        for x, y in pts:
            out.append("    {%5d,%5d}," % (int(round(x)), int(round(y))))
        out.append("};")
        if ("open" in lp) or ("zone" in lp) or ("assist" in lp):
            # 三张 341 字节的 0/1 表合成一张【位掩码】表，省 2/3 的 Flash。
            #   bit0 = 拉直的开环段（车会横穿折返黑带，光电必须退出）
            #   bit1 = 弯道（光电板在车底，看到弯已经晚了）
            #   bit2 = 光电辅助区（用户逐段指定：按偏差成比例修正 + 丢线搜索）
            n = len(pts)
            fo = lp.get("open") or [0] * n
            fz = lp.get("zone") or [0] * n
            fa = lp.get("assist") or [0] * n
            bits = [(1 if fo[i] else 0) | (2 if fz[i] else 0) | (4 if fa[i] else 0)
                    for i in range(n)]
            runs = []
            for i, value in enumerate(bits, start=1):
                if i == n or bits[i] != value:
                    runs.append((i << 3) | value)
            out.append("/* Zone runs: upper bits are the exclusive end, low 3 bits are the flags. */")
            out.append("static const uint16_t %s%sBits[] = {" % (prefix, lp["c_name"]))
            for i in range(0, len(runs), 12):
                out.append("    " + ", ".join(str(v) for v in runs[i:i + 12]) + ",")
            out.append("};")
        # 2026-11-26：拉直段"按折线侧全白纠偏"已停用，kFullOpenFix 不再导出
        # （省 341 字节 Flash）。build_open_fix() 保留，需要时把下面放开。
        if False and ("openfix" in lp):
            # 拉直段全白时的纠偏方向：-1 左 / 0 不纠 / +1 右（逆时针行驶）
            out.append("/* 拉直段全白纠偏方向：-1 左 / 0 不纠 / +1 右。")
            out.append(" * 方向 = 真实折线（黑带）相对拉直弦的那一侧。 */")
            out.append("static const int8_t %s%sOpenFix[%d] = {"
                       % (prefix, lp["c_name"], n))
            ox = lp["openfix"]
            for i in range(0, n, 40):
                out.append("    " + ",".join(str(int(v)) for v in ox[i:i + 40]) + ",")
            out.append("};")
        if "lm" in lp:
            out.append("/* 地标表 {x, y, kind}，坐标已吸附到本路径的采样点上。")
            out.append(" *   kind 1 = 十字（4~5 路全压）  2 = Y 口（两段线中间有洞）")
            out.append(" *        3 = 120 度折返横穿点     4 = 直角 / 急弯 */")
            out.append("static const int16_t %s%sLm[%d][3] = {"
                       % (prefix, lp["c_name"], len(lp["lm"])))
            for x, y, kd in lp["lm"]:
                out.append("    {%5d,%5d,%2d}," % (x, y, kd))
            out.append("};")
        if "cp" in lp:
            out.append("/* 环岛相切点 {x, y, seg}：黑带（原始折线）与平滑线贴合的地方。")
            out.append(" * 车跑到这里时，循迹正常的话五路应该报 00100。 */")
            # 第 4 列（向外推的方向符号）已经不读了：全白时改成按最后读数找线，
            # 不再"按路线外侧推"。省下 9x2 字节，也免得以后又有人拿它去推。
            out.append("static const int16_t %s%sCp[%d][3] = {"
                       % (prefix, lp["c_name"], len(lp["cp"])))
            for x, y, sg, sn in lp["cp"]:
                out.append("    {%5d,%5d,%3d}," % (x, y, sg))
            out.append("};")
        out.append("")
    out.append("#endif /* TRACK_PATH_" + (prefix or "MAIN") + "_H */")
    return "\n".join(out) + "\n"


def emit_js(tracks):
    def arr(points):
        return ", ".join("[%.4f, %.4f]" % (x / 1000.0, y / 1000.0) for x, y in points)

    out = ["/* 赛道中心线，单位 m。由 tools/track/round_corners.py 生成：",
           " *   big    track.json 的一整圈（= 固件 kFull），尖角已平滑成圆弧；",
           " *          点它发 MPOS，车才会落在真正要跑的线上。J1/J2 在平滑时被钉住。",
           " *   small  track_small.json 的 80×120cm 调试矩形（已平滑，与固件参考线一致）。",
           " */",
           "export const tracks = ["]
    for track in tracks:
        out.append("  {")
        out.append('    id: "%s", label: "%s",' % (track["id"], track["label"]))
        out.append("    points: [%s]," % arr(track["points"]))
        out.append("  },")
    out.append("];")
    return chr(10).join(out) + chr(10)


def load_polygon(path):
    """读只有一条闭合折线的赛道图（调试矩形），返回【原始】点列。

    是否平滑由调用方决定：上位机显示与固件参考线要保持一致，
    所以现在两边都用平滑后的点（直角在 pure-pursuit 里曲率无穷大）。"""
    with io.open(path, encoding="utf-8") as f:
        data = json.load(f)
    nodes = data["nodes"]
    pts = [(nodes[n][0] * 1000.0, nodes[n][1] * 1000.0)
           for n in data["loops"][0]["nodes"]]
    return pts + [pts[0]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sigma", type=float, default=100.0, help="平滑半径 mm（≈圆角半径）")
    ap.add_argument("--spacing", type=float, default=50.0, help="输出点间距 mm")
    ap.add_argument("--track", default=TRACK_JSON, help="输入的 track.json")
    ap.add_argument("--header", default=C_HEADER, help="输出的 C 头文件")
    ap.add_argument("--prefix", default="", help="C 数组名前缀，例如 Small")
    ap.add_argument("--kthresh", type=float, default=0.0010,
                    help="弯道判定曲率门限 /mm，越大越保守（弯道越少）")
    ap.add_argument("--margin", type=float, default=80.0,
                    help="弯道标记两侧各扩多少 mm")
    ap.add_argument("--minstraight", type=float, default=250.0,
                    help="短于这个长度的直道并进弯道")
    args = ap.parse_args()

    with io.open(args.track, encoding="utf-8") as f:
        data = json.load(f)
    nodes = data["nodes"]

    # 拉直段（可选）：只改喂给固件的路径，不改 track.json 里的真实坐标。
    # nodes_true 留给上位机画"真实黑带"背景，两个坐标系不能混。
    nodes_true = {k: list(v) for k, v in nodes.items()}

    # 角点替换（2026-11-25，用户要求）：只改喂给固件的路径，track.json 与
    # 上位机背景仍用真实坐标。格式 {被替换的节点: (x 取哪个节点, y 取哪个节点)}。
    #   M09 -> x 取 M13、y 取 M09：右移 106mm
    #   M20 -> x 取 M20、y 取 M25：下移 146mm
    CORNER_OVERRIDES = {
        "M09": ("M13", "M09"),
        "M20": ("M20", "M25"),
    }
    for nm, (xs, ys) in CORNER_OVERRIDES.items():
        if (nm in nodes) and (xs in nodes_true) and (ys in nodes_true):
            new_xy = [nodes_true[xs][0], nodes_true[ys][1]]
            print("  角点替换 %s: (%.0f,%.0f) -> (%.0f,%.0f)mm"
                  % (nm, nodes[nm][0] * 1000.0, nodes[nm][1] * 1000.0,
                     new_xy[0] * 1000.0, new_xy[1] * 1000.0))
            nodes[nm] = new_xy

    chords = []
    if "straight_sections" in data:
        print("拉直段：")
        chords = apply_straight_sections(nodes, data["loops"][0]["nodes"],
                                         data["straight_sections"])
    else:
        print("拉直段：无")

    # J1/J2 交点坐标：平滑时钉住，避免环岛与主线脱开
    pins = [(nodes[n][0] * 1000.0, nodes[n][1] * 1000.0)
            for n in data.get("junction_nodes", [])]

    loops = []
    for index, lp in enumerate(data["loops"]):
        core = [(nodes[n][0] * 1000.0, nodes[n][1] * 1000.0) for n in lp["nodes"]]
        if math.hypot(core[0][0] - core[-1][0], core[0][1] - core[-1][1]) < 1e-6:
            core = core[:-1]
        pts = build_loop(core, args.sigma, args.spacing, pins)
        if len(data["loops"]) == 1:
            ident, c_name = "small", "Full"      # 单条环线：<prefix>Full
        else:
            ident, c_name = (IDS[index] if index < len(IDS)
                             else ("loop%d" % index, "kLoop%d" % index))
        loops.append({"id": ident, "label": lp["name"], "c_name": c_name,
                      "points": pts,
                      "raw_len": polyline_length(core + [core[0]])})

    # ---- 拼"完整一圈"：主环 + 右环岛(J2 进出) + 左环岛(J1 进出) ----
    def ensure_ccw(points):
        """统一成逆时针。track.json 里左环岛是顺时针（L01 在 J1 的右上方），
        逆时针跑时必须反着用，否则进环方向会往右上而不是左下。"""
        area = 0.0
        for i in range(len(points) - 1):
            x, y = points[i]
            nx, ny = points[i + 1]
            area += x * ny - nx * y
        if area >= 0:
            return list(points)
        return [points[0]] + list(reversed(points[1:-1])) + [points[0]]

    by_id = {lp["id"]: lp for lp in loops}
    if "main" not in by_id:
        # 单条环线的图（80x120 小矩形）：只导出 C 头，不做"拼完整一圈"
        with io.open(args.header, "w", encoding="utf-8", newline="\n") as f:
            f.write(emit_c_header(loops, args.prefix))
        for lp in loops:
            print("%-8s %3d 点，长度 %.3f m" % (lp["label"], len(lp["points"]),
                  polyline_length(lp["points"]) / 1000.0))
        print("已写入: " + args.header)
        return

    main_pts = ensure_ccw(by_id["main"]["points"])
    ring_r = ensure_ccw(by_id["right"]["points"])
    ring_l = ensure_ccw(by_id["left"]["points"])
    # 单独导出的环岛也用逆时针，避免和完整一圈方向不一致
    by_id["left"]["points"] = ring_l
    by_id["right"]["points"] = ring_r

    def nearest_index(points, target):
        return min(range(len(points)),
                   key=lambda k: math.hypot(points[k][0] - target[0],
                                            points[k][1] - target[1]))

    j2 = (nodes["J2"][0] * 1000.0, nodes["J2"][1] * 1000.0)
    i_j2 = nearest_index(main_pts, j2)
    seg_a = main_pts[:i_j2 + 1]          # J1 -> ... -> J2
    seg_b = main_pts[i_j2 + 1:]          # J2 -> ... -> J1
    # ring[0] 和 ring[-1] 是同一个交点：从头接时跳过重复的起点、保留结尾的交点，
    # 下一段正好从交点继续；主环那边不能再跳点，否则接缝处会漏掉一个采样。
    full_pts = seg_a + ring_r[1:] + seg_b + ring_l[1:]
    if math.hypot(full_pts[0][0] - full_pts[-1][0],
                  full_pts[0][1] - full_pts[-1][1]) > 1e-6:
        full_pts.append(full_pts[0])
    full = {"id": "full", "label": "完整一圈", "c_name": "kFull",
            "points": full_pts}
    if chords:
        full["open"] = mark_open_points(full_pts, chords)
        print("开环段占 %d / %d 个采样点" % (sum(full["open"]), len(full["open"])))
        # 拉直段里全白时的纠偏方向（朝折线侧），见 build_open_fix 的注释
        # 停用（见 emit 里 if False 的说明）。要恢复就把这两行一起放开。
        # full["openfix"] = build_open_fix(nodes, nodes_true,
        #                                  data["loops"][0]["nodes"],
        #                                  data["straight_sections"], full_pts)

    # 直道/弯道分类（2026-11-25）：弯道一律纯预建图开环，只有直道让光电闭环。
    # 光电板装在小车正下方，等它看到弯道时车头已经过头了 —— 弯道里任何
    # 光电修正都是滞后的，只会把车推到弯外，所以整条弯道都要关掉。
    full["zone"] = classify_zones(full_pts, args.kthresh, args.margin,
                                  args.minstraight)
    straight_mm = 0.0
    for i in range(len(full_pts)):
        if full["zone"][i] == 0:
            j = (i + 1) % len(full_pts)
            straight_mm += math.hypot(full_pts[j][0] - full_pts[i][0],
                                      full_pts[j][1] - full_pts[i][1])
    print("直道(光电闭环) %d / %d 个采样点，%.0f mm，占一圈 %.0f%%"
          % (full["zone"].count(0), len(full["zone"]), straight_mm,
             100.0 * straight_mm / polyline_length(full_pts)))

    # 地标表：十字 / Y 口 / 120° 折返横穿点 / 直角
    full["lm"] = build_landmarks(nodes, nodes_true, data, full_pts)
    cnt = {1: 0, 2: 0, 3: 0, 4: 0}
    for _, _, kd in full["lm"]:
        cnt[kd] = cnt.get(kd, 0) + 1
    print("地标 %d 个：十字 %d、Y口 %d、120°折返 %d、直角 %d"
          % (len(full["lm"]), cnt[1], cnt[2], cnt[3], cnt[4]))

    # 相切点：两个环岛的黑带（原始折线）与平滑线贴合的采样点。
    # 路口（J1/J2）要排除：它们是被 pin 住的交点，不是"边中段相切"。
    junction_xy = [(nodes[n][0] * 1000.0, nodes[n][1] * 1000.0)
                   for n in data.get("junction_nodes", []) if n in nodes]
    cps = []
    for idx in (1, 2):
        raw_core_ring = [(nodes_true[n][0] * 1000.0, nodes_true[n][1] * 1000.0)
                         for n in data["loops"][idx]["nodes"]]
        cps += build_checkpoints(by_id[("left", "right")[idx - 1]]["points"],
                                 raw_core_ring, full_pts,
                                 exclude_xy=junction_xy)
    full["cp"] = cps
    print("环岛相切点 %d 个" % len(cps))

    # 用户逐段指定的光电辅助区（其余仍然纯开环）
    full["assist"] = build_assist(nodes, full_pts)
    print("光电辅助区 %d / %d 个采样点" % (sum(full["assist"]), len(full["assist"])))

    loops_out = [full] + [lp for lp in loops if lp["id"] in ("left", "right")]
    # 上位机画两张图：大赛道（完整一圈）和小赛道。主环/环岛的单独曲线会和
    # 完整一圈重叠、悬停时各管各的，所以不导出。
    # 小赛道也做同样的平滑：上位机画的就是固件 kSmall 参考的那条线，
    # 两者必须一致（直角在 pure-pursuit 里曲率无穷大，车根本跟不住）。
    small_core = load_polygon(SMALL_JSON)
    if math.hypot(small_core[0][0] - small_core[-1][0],
                  small_core[0][1] - small_core[-1][1]) < 1e-6:
        small_core = small_core[:-1]
    small = {"id": "small", "label": "小赛道",
             "points": build_loop(small_core, args.sigma, args.spacing, [])}
    with io.open(args.header, "w", encoding="utf-8", newline="\n") as f:
        f.write(emit_c_header(loops_out, args.prefix))
    with io.open(JS_TRACK, "w", encoding="utf-8", newline="\n") as f:
        js = emit_js([{"id": "big", "label": "大赛道", "points": full["points"]}, small])
        # 原始折线（未平滑）+ 节点名：上位机当黑色背景画，节点名用来沟通"在哪个位置"
        raw_core = [nodes_true[n] for n in data["loops"][0]["nodes"]]
        raw_pts = [[round(x, 4), round(y, 4)] for x, y in raw_core]
        js += chr(10) + "/* 原始折线（未平滑，纯背景）：帮助对照平滑线改了多少 */" + chr(10)
        # 三条环线各自的原始折线（主环 + 左右环岛），上位机按当前图源显示
        def fmt_ring(core):
            """环线首尾要闭合：track.json 的节点列表不重复末点，折线会缺一条边。"""
            pts = list(core)
            if pts[0] != pts[-1]:
                pts.append(pts[0])
            return "[" + ", ".join("[%s, %s]" % (round(x, 4), round(y, 4)) for x, y in pts) + "]"

        def raw_loop(idx):
            return fmt_ring([nodes_true[n] for n in data["loops"][idx]["nodes"]])

        js += "export const sharpBig = [" + ", ".join(
            raw_loop(i) for i in range(min(3, len(data["loops"])))) + "];" + chr(10)
        # 小图：只有一条
        small_data = json.load(io.open(SMALL_JSON, encoding="utf-8"))
        small_raw = [small_data["nodes"][n] for n in small_data["loops"][0]["nodes"]]
        js += "export const sharpSmall = [" + fmt_ring(small_raw) + "];" + chr(10)
        js += "/* 角点名字（与 track.json 节点名一致），用于定位「第几段在哪里」 */" + chr(10)
        corners_big = []
        for li in range(min(3, len(data["loops"]))):
            for n in data["loops"][li]["nodes"]:
                corners_big.append('{ name: "%s", x: %s, y: %s }'
                                   % (n, round(nodes_true[n][0], 4), round(nodes_true[n][1], 4)))
        js += "export const cornersBig = [" + ", ".join(corners_big).replace('"', chr(34)) + "];" + chr(10)
        corners_small = ['{ name: "%s", x: %s, y: %s }'
                         % (n, round(small_data["nodes"][n][0], 4), round(small_data["nodes"][n][1], 4))
                         for n in small_data["loops"][0]["nodes"]]
        js += "export const cornersSmall = [" + ", ".join(corners_small).replace('"', chr(34)) + "];" + chr(10)
        f.write(js)

    for lp in loops:
        new_len = polyline_length(lp["points"])
        kmax = 0.0
        p = lp["points"]
        for i in range(1, len(p) - 1):
            a, b, c = p[i - 1], p[i], p[i + 1]
            d1 = math.atan2(b[1] - a[1], b[0] - a[0])
            d2 = math.atan2(c[1] - b[1], c[0] - b[0])
            da = abs(((d2 - d1 + math.pi) % (2 * math.pi)) - math.pi)
            step = (math.hypot(b[0] - a[0], b[1] - a[1]) + math.hypot(c[0] - b[0], c[1] - b[1])) / 2
            if step > 5.0:
                kmax = max(kmax, da / step)
        # kmax 单位是 rad/mm，半径 = 1/kmax mm
        print("%-8s %3d 点，长度 %.3f -> %.3f m，最大曲率 %.2f /m（半径 %.0f mm）" %
              (lp["label"], len(lp["points"]),
               lp["raw_len"] / 1000.0, new_len / 1000.0,
               kmax * 1000, 1.0 / kmax if kmax else 0))
    print("%-8s %3d 点，长度 %.3f m（直角，不平滑）" %
          (small["label"], len(small["points"]), polyline_length(small["points"]) / 1000.0))
    print("已写入：\n  " + C_HEADER + "\n  " + JS_TRACK)


if __name__ == "__main__":
    main()
