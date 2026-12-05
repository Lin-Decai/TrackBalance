#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把上位机采集的 status.log 解析成紧凑时间线，便于分析循迹行为。

用法（在 BalanceCar 目录）：
    python tools/log_timeline.py                    # 最新一份日志
    python tools/log_timeline.py <日志目录或status.log>
    python tools/log_timeline.py --from 30 --to 60  # 只看第 30~60 条 STATUS
    python tools/log_timeline.py --only-lost        # 只看 STA=1（丢线）附近
    python tools/log_timeline.py --only-ring        # 只看环岛段

输出列：
    #   序号
    RG  环岛状态 0 正常 1 环岛中（跑圆或出环盲走）
    ST  循迹状态 STA 0正常 1丢线
    B   五路位图（十六进制）
    POS 光电偏差 -100..100
    ST' 最终转向输出
    PP PD PY PH  四个分项
    RC  回正窗口剩余 ms
    OF  偏离中心时长 ms
    SP  目标速度
"""
import argparse
import glob
import io
import os
import re
import sys

KEY_RE = re.compile(r"([A-Z][A-Z0-9_]*)=(\S+)")


def find_log(path):
    if path:
        if os.path.isdir(path):
            return os.path.join(path, "status.log")
        return path
    logs = sorted(glob.glob("tools/BluetoothConsole/logs/*/status.log"),
                  key=os.path.getmtime)
    if not logs:
        sys.exit("找不到日志：tools/BluetoothConsole/logs/*/status.log")
    return logs[-1]


def parse(path):
    rows = []
    with io.open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if "\t接收\tSTATUS " not in line:
                continue
            body = line.split("\t接收\tSTATUS ", 1)[1]
            kv = dict(KEY_RE.findall(body))
            rows.append(kv)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path", nargs="?")
    ap.add_argument("--from", dest="start", type=int, default=0)
    ap.add_argument("--to", dest="end", type=int, default=0)
    ap.add_argument("--only-lost", action="store_true")
    ap.add_argument("--only-ring", action="store_true")
    args = ap.parse_args()

    path = find_log(args.path)
    rows = parse(path)
    if not rows:
        sys.exit("日志里没有 STATUS 记录：" + path)

    print("日志: %s  共 %d 条 STATUS" % (path, len(rows)))
    print("%4s %3s %3s %4s %5s %7s %6s %6s %6s %6s %5s %6s %5s" % (
        "#", "RG", "ST", "B", "POS", "STEER", "PP", "PD", "PY", "PH", "RC", "OF", "SP"))

    end = args.end if args.end > 0 else len(rows)
    for index, kv in enumerate(rows):
        if index < args.start or index >= end:
            continue
        if args.only_lost and kv.get("STA") != "1":
            continue
        if args.only_ring and kv.get("RG") == "0":
            continue
        print("%4d %3s %3s %4s %5s %7s %6s %6s %6s %6s %5s %6s %5s" % (
            index,
            kv.get("RG", "?"), kv.get("STA", "?"), kv.get("B", "?"),
            kv.get("POS", "?"), kv.get("STEER", "?"),
            kv.get("PP", "?"), kv.get("PD", "?"),
            kv.get("PY", "?"), kv.get("PH", "?"),
            kv.get("RC", "?"), kv.get("OF", "?"), kv.get("SP", "?")))


if __name__ == "__main__":
    main()
