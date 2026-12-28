# SPDX-License-Identifier: Apache-2.0
"""离线检查 PECtrl 单次采集的 CSV。仅读取数据与本检出的 C 定义，不访问 CCS。"""
import argparse
import csv
import hashlib
import json
import math
import re
from pathlib import Path

cli = argparse.ArgumentParser(description=__doc__)
cli.add_argument("record", type=Path)
cli.add_argument("--source", choices=("unknown", "board", "synthetic", "simulation"), default="unknown")
cli.add_argument("--board")
cli.add_argument("--firmware")
cli.add_argument("--run")
cli.add_argument("--event", type=int, help="额外查看的事件号")
cli.add_argument("--event-step", type=int, default=1, help="相邻记录预期的事件间隔，抽取记录请显式指定")
args = cli.parse_args()
if not 0 < args.event_step < 2**32:
    cli.error("事件间隔必须在 1 至 4294967295 之间")
path = args.record.resolve(strict=True)
root = Path(__file__).resolve().parents[4]
if path.is_relative_to((root / "Build/Simulink").resolve()):
    if args.source == "board":
        cli.error("请核对数据来源，不能把模型结果目录中的文件直接标为实测")
    if args.source == "unknown":
        args.source = "simulation"

# 位定义只用于解释与本检出相符的固件。没有定义的位保留十六进制值。
target = (root / "A00_Products/DTP/F28335/F28335_Target.h").read_text(encoding="utf-8")
io = (root / "A04_Interface/Drive_IO.h").read_text(encoding="utf-8")
raw = (root / "A01_BSW/Drivers/F28335/F28335_Drv.h").read_text(encoding="utf-8")
required = int(re.search(r"#define\s+PE_ZERO_SAMPLES\s+(\d+)", target)[1])
bits = {
    "faults": {1 << int(k): name for name, k in re.findall(r"#define\s+(PE_F_\w+)\s+\(1UL\s*<<\s*(\d+)\)", io)},
    "zero_reason": {int(k): name for name, k in re.findall(r"(PE_ZERO_\w+)\s*=\s*(\d+)", target)},
    "rdc_flags": {int(k, 16): name for name, k in re.findall(r"(PE_RDC_\w+)\s*=\s*(0x[\da-fA-F]+)", target + raw)},
    "zero_bad": {1 << i: label for i, label in enumerate(("A", "B", "C", "U", "V", "W", "Idc1", "Idc2"))},
    "trip_phases": {1 << i: label for i, label in enumerate(("A", "B", "C", "U", "V", "W"))},
}

# CSV 表头忽略大小写。保留历史导出列，在线读取按 C 标识符精确匹配。
aliases = {
    "target.in.evt": "event", "target.in.sample": "sample",
    "target.in.now": "nominal_us", "raw.irq_time": "time_us",
    "target.out.flt": "faults", "target.rdc.flt": "rdc_flags",
    "target.zero.cnt": "zero_count", "target.zero.is_ready": "zero_ready",
    "target.zero.is_pending": "zero_pending", "target.zero.bad_ch_mask": "zero_bad",
    "target.trip_phs_mask": "trip_phases", "target.spi_err": "spi_errors",
    "target.rte.pwm.is_inhibit_cmd": "inhibited", "target.out.gate_req.is_valid": "request",
    "raw.is_adc_ready": "adc_ready",
    "target.input.event": "event", "target.input.sample": "sample",
    "target.input.now_us": "nominal_us", "raw.irq_us": "time_us", "irq_us": "time_us",
    "target.output.faults": "faults", "target.rdc.fault": "rdc_flags",
    "target.zero.count": "zero_count", "target.zero.ready": "zero_ready",
    "target.zero.pending": "zero_pending", "target.zero.reason": "zero_reason",
    "target.zero.bad_channels": "zero_bad", "target.trip_phases": "trip_phases",
    "target.adc_misses": "adc_misses", "target.spi_errors": "spi_errors",
    "target.reentries": "reentries", "target.rte.pwm.inhibited": "inhibited",
    "target.output.request.valid": "request", "raw.adc_ready": "adc_ready",
}
flags = {"zero_ready", "zero_pending", "inhibited", "request", "trip_exit", "adc_ready", "offsets_used", "enable", "raw_io"}
signals = set(bits) | {"trip_exit", "adc_misses", "spi_errors", "reentries"}
columns = set(aliases.values()) | flags | {"load_id"}
origin = {"source": args.source, "board": args.board, "firmware": args.firmware, "run": args.run}
report = {"origin": origin, "missing_identity": [k for k in ("board", "firmware", "run") if not origin[k]],
          "file": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
          "zero_samples": required, "expected_event_step": args.event_step}
rows = []
breaks = []
with path.open("r", encoding="utf-8-sig", newline="") as fp:
    reader = csv.reader(fp, strict=True)
    header = [s.strip().lower() for s in next(reader, [])]
    keys = [aliases.get(s, s) for s in header]
    keep = {i: k for i, k in enumerate(keys) if k in columns}
    found = set(keep.values())
    if len(keep) != len(found):
        cli.error("存在重复观测列或同一信号的多个别名")
    if not found & {"event", "time_us", "nominal_us"} or not found & (signals | flags | {"zero_count"}):
        cli.error("需要事件号或时间列以及至少一列已知诊断量，请核对 CSV 表头")
    for fields in reader:
        if not fields:
            continue
        if len(fields) != len(header):
            cli.error(f"第 {reader.line_num} 行列数与表头不符")
        row = {"line": reader.line_num}
        for i, name in keep.items():
            cell = fields[i].strip().lower()
            try:
                if name == "time_us":
                    value = float(cell)
                    if not math.isfinite(value):
                        raise ValueError
                else:
                    if name in flags and cell in ("false", "true"):
                        cell = str(int(cell == "true"))
                    value = int(cell, 16 if cell.startswith("0x") else 10)
                    if not 0 <= value < 2**32 or (name in flags and value not in (0, 1)):
                        raise ValueError
            except ValueError:
                cli.error(f"第 {reader.line_num} 行 {name} 数据缺失或格式错误")
            row[name] = value
        if rows:
            prev = rows[-1]
            if "event" in found and (row["event"] - prev["event"]) % 2**32 != args.event_step:
                breaks.append({"line": row["line"], "from_event": prev["event"], "to_event": row["event"]})
            if "time_us" in found and row["time_us"] <= prev["time_us"]:
                breaks.append({"line": row["line"], "time_us": row["time_us"], "previous_us": prev["time_us"]})
        rows.append(row)
if not rows:
    cli.error("没有采样数据")
report.update(rows=len(rows), fields=sorted(found), discontinuities=len(breaks), first_discontinuities=breaks[:5])
report["missing_zero_fields"] = sorted({"zero_count", "zero_ready", "zero_pending", "zero_reason", "zero_bad"} - found)
# 只定位首个可见证据。累计计数非零、锁存故障或首帧异常不代表当拍首发。
watch = signals & found
# Ideal 工况的 RAW_IO 和 ADC_READY 同为零，该工况不经过原始采集和校零。
first = next((i for i, r in enumerate(rows) if any(r[k] for k in watch) or
              (r.get("raw_io") != 0 and r.get("adc_ready") == 0)), None)
report["first_evidence_line"] = None if first is None else rows[first]["line"]
focus = {"last": len(rows) - 1}
if first is not None:
    focus["first"] = first
    report["at_record_start"] = first == 0
    report["evidence_fields"] = sorted(k for k in watch if rows[first][k])
    if rows[first].get("raw_io") != 0 and rows[first].get("adc_ready") == 0:
        report["evidence_fields"].append("adc_ready")
if args.event is not None:
    selected = [i for i, r in enumerate(rows) if r.get("event") == args.event]
    if len(selected) != 1:
        cli.error("指定事件缺失或不唯一，请按一次采集分段")
    focus["selected"] = selected[0]
for label, index in focus.items():
    row = rows[index]
    decoded = {}
    for key, labels in bits.items():
        if key not in row:
            continue
        decoded[key] = [v for k, v in labels.items() if row[key] & k]
        other = row[key] & ~sum(labels)
        if other:
            decoded[key].append(hex(other))
    count, ready, pending, reason = (row.get("zero_" + k) for k in ("count", "ready", "pending", "reason"))
    state = "insufficient_data"
    if row.get("raw_io") == 0:
        state = "not_applicable"
    elif ((count is not None and count > required) or
            (ready and (pending or reason or count not in (None, required))) or
            (pending and count not in (None, required))):
        state = "check_snapshot_or_version"
    elif ready:
        state = "ready"
    elif reason:
        state = "rejected_or_interrupted"
        if count == required and ready == 0 and "PE_ZERO_INTERRUPTED" in decoded["zero_reason"]:
            state = "commit_interrupted"
    elif pending:
        state = "pending_review"
    elif count is not None and count < required:
        state = "count_incomplete"
    elif count == required and ready == 0:
        state = "commit_unconfirmed"
    report[label] = {"row": row, "decoded": decoded, "zero_state": state}
    if label != "last":
        report[label]["previous"] = rows[index-1] if index else None
        report[label]["next"] = rows[index+1] if index+1 < len(rows) else None
print(json.dumps(report, ensure_ascii=True, indent=2))
