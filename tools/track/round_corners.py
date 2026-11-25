#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把预建图中心线的尖角改成圆角，生成两份产物：

  1. BalanceCar/App/track_path.h                 固件内置路径表（mm，int16，只有大赛道）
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
C_HEADER = os.path.join(BALANCE, "App", "track_path.h")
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
        pts = lp["points"]
        out.append("/* loop %s: %d pts (closed), length %.3f m */" %
                   (lp["label"], len(pts), polyline_length(pts) / 1000.0))
        out.append("static const int16_t %s%s[%d][2] = {" % (prefix, lp["c_name"], len(pts)))
        for x, y in pts:
            out.append("    {%5d,%5d}," % (int(round(x)), int(round(y))))
        out.append("};")
        if "open" in lp:
            out.append("/* 1 = 拉直的开环段：光电不参与转向 */")
            out.append("static const uint8_t %s%sOpen[%d] = {" % (prefix, lp["c_name"], len(pts)))
            fl = lp["open"]
            for i in range(0, len(fl), 40):
                out.append("    " + ",".join(str(int(v)) for v in fl[i:i + 40]) + ",")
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
