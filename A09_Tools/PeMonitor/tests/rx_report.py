"""离线复算 rx_trials 输出。只用标准库，按原序号独立核对合成源和超限事件。"""

import argparse
import hashlib
import json
import sqlite3
from collections import Counter
from contextlib import closing
from pathlib import Path
from statistics import median


def read(path):
    return json.loads(path.read_bytes())


def quantile(hist, percent):
    threshold = sum(hist.values()) * percent
    count = 0
    for ns, n in sorted(hist.items()):
        count += n
        if count * 100 >= threshold:
            return ns


def audit(folder, record, rate, jobs):
    """用 SQL 检查原件。分位数只用同一目标在本轮内的相邻间隔。"""
    db = folder / "record/capture.sqlite"
    evidence = read(folder / "evaluation.json")
    with db.open("rb") as stream:
        assert hashlib.file_digest(stream, "sha256").hexdigest() == evidence["source_sha256"]
    gaps = [json.loads(line) for line in (folder / "rx-gaps.jsonl").read_bytes().splitlines()]
    limit = (50 if rate == 200 else 100) * 1_000_000
    targets = {}
    expected = Counter()
    with closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True)) as con:
        meta = json.loads(con.execute("select metadata from session").fetchone()[0])
        assert meta["complete"] and not meta["queue"]["lost"]
        assert meta["record_id"] == record["record_id"]
        for ident in (320, 321):
            hist = Counter()
            ticks = Counter()
            errors = []
            prev = None
            n = 0

            def account(left, right, first, last):
                if right - left > limit and (rate == 200 or ident == 320):
                    expected[left, right, first, last] += 1
                    errors.append((right - left, first, last))

            for seq, ns, tick in con.execute(
                "select seq,ns,timestamp from frames where can_id=? order by seq", (ident,)
            ):
                if prev is None:
                    leading = ns - meta["start_ns"]
                    account(meta["start_ns"], ns, None, seq)
                else:
                    hist[ns - prev[1]] += 1
                    ticks[(tick - prev[2]) * meta["tick_ns"]] += 1
                    account(prev[1], ns, prev[0], seq)
                prev = (seq, ns, tick)
                n += 1
            trailing = meta["end_ns"] - prev[1]
            account(prev[1], meta["end_ns"], prev[0], None)
            assert n > 1 and min(hist) >= 0 and min(leading, trailing) >= 0
            if rate == 200:
                assert ticks == {10_000_000: n - 1}
            targets[ident] = dict(
                frames=n,
                intervals=n - 1,
                zero=hist[0],
                leading_ns=leading,
                trailing_ns=trailing,
                p95_ns=quantile(hist, 95),
                p99_ns=quantile(hist, 99),
                max_host_ns=max(leading, trailing, max(hist)),
                min_device_ns=min(ticks),
                max_device_ns=max(ticks),
                failures=errors,
                first=errors[0] if errors else None,
                longest=max(errors, key=lambda x: x[0], default=None),
            )
        assert sum(t["frames"] for t in targets.values()) == meta["committed_frames"]
    actual = Counter(
        (g["left_ns"], g["right_ns"], h["previous_seq"], h["seq"]) for g in gaps for h in g["hits"]
    )
    assert actual == expected
    assert len(gaps) == record["rx_diagnosis"]["intervals"]
    assert len(gaps) == len({(g["edge"], g["left_ns"], g["right_ns"]) for g in gaps})
    for event in gaps:
        timing = event["receive_timing"]
        if timing:
            assert timing["return_gap_ns"] == sum(
                timing[k] for k in ("receive_ns", "empty_total_ns", "outside_ns")
            )
        event["job_indices"] = [
            i for i, (a, b) in enumerate(jobs) if a < event["right_ns"] and b > event["left_ns"]
        ]
    trace = evidence.get("trace")
    if trace:
        assert trace["status"] == "COMPLETE"
        step = rate // 100
        with (folder / "record/rx-trace.jsonl").open("rb") as f:
            header = json.loads(next(f))
            assert header["source_sha256"] == evidence["source_sha256"]
            for i in range(trace["rows"]):
                line = json.loads(next(f))
                assert line["first_seq"] == meta["start_seq"] + i * step and line["count"] == step
            assert json.loads(next(f))["kind"] == "end" and not f.read()
        assert trace["rows"] * step == meta["committed_frames"] and trace["empty_calls"] == 0
    return dict(
        queue=meta["queue"],
        source_sha256=evidence["source_sha256"],
        targets=targets,
        gaps=gaps,
        trace=trace,
    )


def report(root):
    cases = {}
    for name, rate, seconds, rounds, mode, trace in read(root / "schedule.json"):
        folder = root / name
        m = read(folder / "measurement.json")
        cli = read(folder / "cli.json")
        assert (rate, seconds, rounds, mode, trace) == (
            m["rate"],
            m["seconds"],
            cli["planned"],
            m["mode"],
            m["trace"],
        )
        assert m["exit_code"] == cli["exit_code"] and not m["queue"]["lost"]
        if m["gui_seq"] is not None:
            m["viewer"] = read(folder / "viewer.json")
            assert m["gui_seq"] == m["processed"]
        m["rounds"] = []
        for row in cli["rounds"]:
            if row["result"] == "NOT_RUN":
                continue
            audit_row = audit(folder / "run" / f"round{row['round']}", row, rate, m["jobs"])
            m["rounds"].append(
                dict(row, **audit_row, seal_ns=m["sealed_ns"][row["record_id"]] - row["end_ns"])
            )
        assert len(m["rounds"]) == cli["started"] == len(m["frames"])
        cases[name] = m
    costs = {}
    for rate in (200, 5300):

        def delta(measure):
            values = []
            for i in (1, 2, 3):
                pair = f"{rate}_{i}_"
                values.append(measure(cases[pair + "on"]) - measure(cases[pair + "off"]))
            return dict(deltas=values, median=median(values))

        costs[rate] = dict(
            cpu_ns=delta(lambda m: m["cpu_ns"]),
            peak_bytes=delta(lambda m: m["peak_bytes"]),
            seal_ns=delta(lambda m: m["rounds"][0]["seal_ns"]),
        )
    return dict(costs=costs, cases=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    data = report(args.dir)
    with args.output.open("x", encoding="utf-8") as out:
        json.dump(data, out, ensure_ascii=False, indent=2)
    print(json.dumps(data["costs"]))
