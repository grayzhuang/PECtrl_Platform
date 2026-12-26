# SPDX-License-Identifier: Apache-2.0
"""在同一触发沿的两个时基间查找最近的实测点，不插值或外推。"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

cli = argparse.ArgumentParser(description=__doc__)
cli.add_argument("scope", type=Path)
cli.add_argument("--channel", required=True)
cli.add_argument("--unit", required=True)
cli.add_argument("--trigger", required=True, help="两份记录共同触发事件的名称与边沿")
cli.add_argument("--board-trigger-us", required=True, type=float)
cli.add_argument("--scope-trigger-us", required=True, type=float)
cli.add_argument("--event-us", required=True, type=float, help="目标事件在板端实测时基上的时间")
cli.add_argument("--max-skew-us", required=True, type=float)
args = cli.parse_args()
times = [args.board_trigger_us, args.scope_trigger_us, args.event_us, args.max_skew_us]
if not all(math.isfinite(x) for x in times) or args.max_skew_us < 0:
    cli.error("请核对时间戳和允许的时间偏差")
if not all(s.strip() for s in (args.channel, args.unit, args.trigger)) or args.channel == "time_us":
    cli.error("需要明确的通道、单位和同一触发点")
query = args.scope_trigger_us + (args.event_us - args.board_trigger_us)
if not math.isfinite(query):
    cli.error("时基换算溢出")
best = None
with args.scope.open("r", encoding="utf-8-sig", newline="") as fp:
    reader = csv.reader(fp, strict=True)
    header = [s.strip() for s in next(reader, [])]
    if header.count("time_us") != 1 or header.count(args.channel) != 1:
        cli.error("需有唯一的 time_us 列和指定通道列")
    ti, yi = header.index("time_us"), header.index(args.channel)
    for row in reader:
        if not row:
            continue
        try:
            t, y = float(row[ti]), float(row[yi])
            if len(row) != len(header) or not math.isfinite(t) or not math.isfinite(y):
                raise ValueError
        except (IndexError, ValueError):
            cli.error(f"第 {reader.line_num} 行的采样记录不完整")
        if best is None:
            start = t
        elif t <= stop:
            cli.error(f"第 {reader.line_num} 行时间不递增，请先按触发段拆分记录")
        stop = t
        delta = t - query
        if best is None or abs(delta) < abs(best["skew_us"]):
            best = {"line": reader.line_num, "time_us": t, "skew_us": delta, "value": y}
            tied = False
        elif abs(delta) == abs(best["skew_us"]):
            tied = True
if best is None:
    cli.error("示波记录为空")
status = "matched"
if not start <= query <= stop:
    status = "outside_capture"
elif abs(best["skew_us"]) > args.max_skew_us:
    status = "skew_exceeded"
elif tied:
    status = "ambiguous"
print(json.dumps({
    "file": str(args.scope.resolve()), "sha256": hashlib.sha256(args.scope.read_bytes()).hexdigest(),
    "channel": args.channel, "unit": args.unit, "trigger": args.trigger,
    "board_trigger_us": args.board_trigger_us, "scope_trigger_us": args.scope_trigger_us,
    "event_us": args.event_us, "expected_scope_us": query, "range_us": [start, stop],
    "max_skew_us": args.max_skew_us, "status": status,
    "sample": best if status == "matched" else None,
}, ensure_ascii=True, indent=2))
