# SPDX-License-Identifier: Apache-2.0
"""运行 PC 工具的参数、输入流和退出码回归。可选输出每例的 LLVM 原始记录。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Framework"))
from case_catalog import catalog, execute


def replay_args(name):
    """TestPeDrive 固定工况的命令参数。输入和参考输出由原仿真生成。"""
    raw = name.startswith(("raw_", "mode")) or "raw1" in name
    motor = 2 if name in ("case2", "switch2") else 1
    speed = name in ("speed", "raw_rdcTimeoutAt")
    trip = {"speed": 31, "raw_exitTripAt": 2200}.get(name, -1)
    args = [motor, "--raw" if raw else "--isr", int(speed), int(raw or name == "switch4"), trip]
    if raw:
        faults = {"adcMissAt": 2240, "rdcTimeoutAt": 2240, "rdcFaultAt": 2240, "badZeroAt": 1220}
        args.extend(at if name == "raw_" + key else -1 for key, at in faults.items())
        mode = int(name[-1]) if name.startswith("mode") else 0
        args.extend([mode & 1, mode >> 1, 4 if mode else 0, 0.999 if mode else 1])
    return list(map(str, args))


def compare(trace, result):
    """按 TestPeDrive 的列和容差逐拍判定。"""
    actual = result.splitlines()
    expected = trace.with_suffix(".isr.csv").read_bytes().splitlines()
    assert expected and len(actual) == len(expected) == len(trace.read_bytes().splitlines()), trace
    for row, (a, b) in enumerate(zip(actual, expected)):
        x, y = a.split(b","), b.split(b",")
        assert len(x) == len(y) == 176, (trace, row)
        for i, (u, v) in enumerate(zip(map(float, x), map(float, y))):
            exact = i in (6, 15, 16, 17) or i >= 96
            assert math.isfinite(u) and (u == v if exact else abs(u-v) < 1e-6), (trace, row, i, u, v)


def run(folder, profiles=None, replay=None):
    frame = b"0 0 0 0 0 0 0 1 1 63 0 48 48 3"
    cases = {}

    def check(name, program, args, code, data=b""):
        exe = folder / (program + (".exe" if os.name == "nt" else ""))
        env = os.environ.copy()
        if profiles:
            env["LLVM_PROFILE_FILE"] = str(profiles / (name + ".profraw"))
        result = subprocess.run([exe, *args], input=data, capture_output=True, env=env, timeout=30)
        if result.returncode != code or (code and result.stdout):
            raise RuntimeError((name, args, result.returncode, result.stderr[:300]))
        cases[name] = str(exe)
        return result.stdout

    lines = check("demo", "pe_demo", [], 0).splitlines()
    assert len(lines) == 2 and lines[0].startswith(b"winding:") and b" A," in lines[0]
    assert lines[1].startswith(b"buck:") and b" V," in lines[1]
    for name, count in (("winding", 1200), ("buck", 6000)):
        trace = check("demo_" + name, "pe_demo", [name], 0).splitlines()
        assert len(trace) == count + 1 and trace[0].startswith(b"time_s,")
    for name, args in (("extra", ["buck", "extra"]), ("unknown", ["missing"])):
        check("demo_" + name, "pe_demo", args, 2)
    check("motor_empty", "pe_export_motor", [], 2)
    check("motor_extra", "pe_export_motor", ["1", "2"], 2)
    check("motor_unknown", "pe_export_motor", ["unknown"], 2)
    for motor in ("01", "02"):
        key = "DTPPMSM_" + motor
        snapshot = json.loads(check("motor" + motor, "pe_export_motor", [key], 0))
        assert snapshot["meta"]["motorId"] == key and snapshot["meta"]["schemaVersion"] == 3
        assert snapshot["configuration"] == dict(phaseCount=6, windingCount=2, windingShiftDeg=30,
                                                   polePairs=3 + int(motor), periodUs=100)

    base = ["1"]
    host = ["2", "--isr", "0", "0", "-1"]
    raw = ["1", "--raw", "0", "1"] + ["-1"] * 5
    for name, args in (("replay", base), ("host", host), ("raw", raw)):
        data = check(name, "pe_replay", args, 0, (frame + b"\n") * 6)
        rows = [[float(v) for v in line.split(b",")] for line in data.splitlines()]
        width = 19 if name == "replay" else 176
        assert len(rows) == 6 and all(len(r) == width and all(map(math.isfinite, r)) for r in rows)
        assert rows[0][:6] == ([0.5] * 6 if name == "raw" else [0] * 6)
        assert rows[0][6:16] == [0] * 10 and rows[0][16:18] == [1, 2]
    for i, args in enumerate([[], ["3"], ["1", "?"], ["1", "?"] + raw[2:], ["1", "?"] + host[2:]]):
        check(f"mode_{i}", "pe_replay", args, 2)
    for col, args, values in [
        (2, host, ["", "0x!", "9" * 80, "-2", "2"]),
        (5, raw, ["", "1x", "1e999", "nan", "-2", "0.5"]),
        (9, raw + ["0", "0", "0", "1"], ["", "0x!", "1e999", "2"])
    ]:
        for i, value in enumerate(values):
            bad = args.copy()
            bad[col] = value
            check(f"option_{col}_{i}", "pe_replay", bad, 2)

    check("empty", "pe_replay", base, 1)
    data = check("end_of_file", "pe_replay", base, 0, frame)
    assert len(data.splitlines()) == 1 and len(data.split(b",")) == 19
    for i, data in enumerate([frame[:-2], b"1e999 " + frame, b"1x " + frame, frame + b" 1", b"1" * 8192]):
        check(f"line_{i}", "pe_replay", base, 4, data + b"\n")
    for i, args in enumerate([base, host]):
        check(f"mask_{i}", "pe_replay", args, 5, frame.replace(b" 63 ", b" 63.5 "))
    if replay:
        traces = [p for p in replay.rglob("*.txt") if p.with_suffix(".isr.csv").is_file()]
        assert len(traces) == len({p.stem for p in traces}) == 31, "需要一轮完整回归的 31 组记录"
        for path in sorted(traces):
            result = check("mbd_" + path.stem, "pe_replay", replay_args(path.stem), 0, path.read_bytes())
            compare(path, result)
    return cases


def profiles_for_build(build, directory, replay):
    """单配置构建中给每个 CTest 及命令行用例分配独立的 LLVM 记录。"""
    directory.mkdir(parents=True)
    _, _, tests = catalog(build)

    def measure(case):
        raw = directory / (case.name + ".profraw")
        result = execute(case, directory / "cases" / case.name, raw)
        if result["status"] != "PASS":
            raise RuntimeError((case.name, result, directory / "cases" / case.name / "stderr.log"))
        # Python 负责启动。LLVM 读取实际写出该条记录的 C 模块或工具映像。
        return case.name, str(case.image)

    def merge(item):
        key, exe = item
        raw = directory / (key + ".profraw")
        if not raw.is_file() or not raw.stat().st_size:
            raise RuntimeError(f"{key} 缺少本轮 LLVM 原始记录 {raw}")
        output = raw.with_suffix(".profdata")
        subprocess.run(["llvm-profdata", "merge", "-sparse", raw, "-o", output], check=True)
        return key, [exe, str(output)]

    with ThreadPoolExecutor(max_workers=5) as pool:
        programs = dict(pool.map(measure, tests))
        tools = run(build, directory, replay)
        assert not programs.keys() & tools.keys()
        programs.update(tools)
        manifest = dict(pool.map(merge, programs.items()))
    (directory / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf8")
    return manifest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--replay", type=Path, help="本轮 TestPeDrive 记录目录")
    parser.add_argument("--profiles", type=Path, help="新建目录并同时收集单配置 CTest 覆盖记录")
    args = parser.parse_args()
    if not __debug__:
        parser.error("测试需要启用 Python 断言")
    folder = args.directory.resolve()
    if args.profiles:
        print(len(profiles_for_build(folder, args.profiles.resolve(), args.replay)), "份覆盖记录")
    else:
        print(len(run(folder, replay=args.replay)), "PC 工具及回放用例通过")
