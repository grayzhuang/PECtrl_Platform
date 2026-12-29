"""预先登记 C、D、E 的顺序，每次启动独立服务，保留所有原始返回码。"""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path


def schedule():
    yield "warmup", 200, 5, 1, "none", True
    for rate in (200, 5300):
        # 200 帧/s 的开启组同时是四种观察负载的共同参照。
        modes = ["off", "on"]
        if rate == 200:
            modes += ["status", "aggregate", "raw", "external"]
        for group in (1, 2, 3):
            for arm in reversed(modes) if group == 2 else modes:
                mode = "none" if arm in ("off", "on") else arm
                yield f"{rate}_{group}_{arm}", rate, 30, 1, mode, arm != "off"
    yield "rate", 5300, 30, 3, "scope", False
    yield "high", 10600, 60, 1, "none", False


def run(root):
    root.mkdir(exist_ok=False, parents=True)
    cases = list(schedule())
    (root / "schedule.json").write_text(json.dumps(cases, indent=2))
    failed = []
    for case, rate, seconds, rounds, mode, trace in cases:
        folder = root / case
        args = [
            sys.executable,
            "-B",
            str(Path(__file__).with_name("batch_load.py")),
            "--output",
            str(folder),
            "--rate",
            str(rate),
            "--seconds",
            str(seconds),
            "--rounds",
            str(rounds),
        ]
        args += ["--gui"] if mode == "scope" else ["--observer", mode]
        if trace:
            args.append("--trace")
        start = time.monotonic_ns()
        with (root / (case + ".log")).open("xb") as out:
            process = subprocess.run(
                args,
                stdout=out,
                stderr=subprocess.STDOUT,
                creationflags=subprocess.CREATE_NO_WINDOW,
            )
        row = dict(
            case=case, start_ns=start, end_ns=time.monotonic_ns(), process_exit=process.returncode
        )
        if process.returncode:
            failed.append(case)
        if (folder / "measurement.json").exists():
            sample = json.loads((folder / "measurement.json").read_bytes())
            result = json.loads((folder / "cli.json").read_bytes())
            row.update(
                cli_exit=sample["exit_code"],
                frames=sample["frames"],
                cpu_s=sample["cpu_ns"] / 1e9,
                peak=sample["peak_bytes"],
                intervals=[r.get("rx_diagnosis", {}).get("intervals") for r in result["rounds"]],
            )
        with (root / "results.jsonl").open("a") as out:
            out.write(json.dumps(row) + "\n")
        print(json.dumps(row), flush=True)
        if "cli_exit" not in row:
            raise RuntimeError(f"{case} 未完成，查看同名日志")
    if failed:
        raise SystemExit(f"独立样本未通过 {failed}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    run(parser.parse_args().output.resolve())
