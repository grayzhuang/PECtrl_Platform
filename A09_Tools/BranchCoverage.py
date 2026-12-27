# SPDX-License-Identifier: Apache-2.0
"""按源码区间汇总 PC LLVM 覆盖证据。清单为 {用例名: [测试库或工具映像路径, profdata 路径]}。"""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def collect(functions):
    """同一用例可能通过多个翻译单元执行同一个头文件函数。"""
    counts = Counter()
    regions = defaultdict(Counter)
    for fn in functions:
        file = Path(fn["filenames"][0]).resolve()
        if not file.is_relative_to(ROOT):
            continue
        source = file.relative_to(ROOT).as_posix()
        if source.startswith("A07_"):
            continue
        name = fn["name"].split(":")[-1]
        # 测试目标单独命名的入口与原文件 main 共用同一组源码区间。
        if (file.name, name) in (("F28335_Main.c", "IT_Board_Start"),
                                 ("Export_Mtr.c", "Test_Export_Mtr_Main"),
                                 ("Loop_Demo.c", "Test_Loop_Demo_Main")):
            name = "main"
        label = source + "::" + name
        counts[label] += fn["count"]
        for line, col, end, stop, yes, no, _, expanded, *_ in fn["branches"]:
            if not expanded:
                regions[label][line, col, end, stop, 1] += yes
                regions[label][line, col, end, stop, 0] += no
    return counts, regions


def export(pair):
    image, profile = pair
    raw = subprocess.check_output(["llvm-cov", "export", image, "-instr-profile=" + str(profile)])
    return collect(json.loads(raw)["data"][0]["functions"])


def report(cases, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    hits = defaultdict(dict)
    totals = defaultdict(Counter)
    details = {}
    with ThreadPoolExecutor(max_workers=5) as pool:
        for case, (counts, regions) in zip(cases, pool.map(export, cases.values())):
            details[case] = {}
            for label, count in counts.items():
                values = regions[label]
                totals[label].update(values)
                if not count:
                    continue
                hits[label][case] = count
                details[case][label] = [count, [
                    [*key[:4], n, values[(*key[:4], 0)]]
                    for key, n in values.items() if key[-1]]]
    missing = {f: [k for k, n in rows.items() if not n] for f, rows in totals.items()}
    total = sum(map(len, totals.values()))
    if not total:
        raise ValueError("无本工程分支数据，请核对清单、覆盖映像及源码路径")
    missed = sum(map(len, missing.values()))
    summary = dict(functions=len(hits), mapped_functions=len(totals), cases=len(cases),
                   hit=total-missed, total=total, missed=missed)
    for name, data in (("bycase", details), ("hits", hits), ("branches", missing), ("summary", summary)):
        (output / (name + ".json")).write_text(json.dumps(data, ensure_ascii=False), encoding="utf8")
    # 这份候选清单每次重建，人工归因和证据应另存。
    with (output / "uncovered.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["函数", "行", "列", "结束行", "结束列", "方向", "状态", "归类", "依据"])
        for label, keys in sorted(missing.items()):
            for *span, outcome in sorted(keys):
                writer.writerow([label, *span, "true" if outcome else "false", "REVIEW", "", ""])
    print("INFO", summary)
    if missed:
        print(f"REVIEW {missed} 个未覆盖方向。先核实用途、上游保证和目标范围，再决定是否补测。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report(json.loads(args.manifest.read_text(encoding="utf-8-sig")), args.output)
