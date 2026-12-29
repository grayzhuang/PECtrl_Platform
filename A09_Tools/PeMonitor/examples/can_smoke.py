"""从已有 CAN 会话采集并检查一个帧键，或对同一封存文件离线复算。"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

from pe_monitor import __version__
from pe_monitor.analysis import TYPES
from pe_monitor.checks import duration_ns, make_rule
from pe_monitor.cli import bitrate
from pe_monitor.config import MonitorError
from pe_monitor.hardware.zlg_vci import BIT_TIMING


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise MonitorError(message)


def arguments():
    p = Parser(description=__doc__, allow_abbrev=False)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--file", type=Path)
    source.add_argument("--session")
    p.add_argument("--index", type=int)
    p.add_argument("--channel", type=int, choices=[0, 1])
    p.add_argument("--mode", choices=["normal", "listen"])
    p.add_argument("--bitrate")
    p.add_argument("--wait-timeout")
    p.add_argument("--duration")
    p.add_argument("--id", type=lambda v: int(v, 0), required=True)
    p.add_argument("--frame", choices=TYPES, required=True)
    p.add_argument("--dlc", type=int, required=True)
    p.add_argument("--max-silence-ms", required=True)
    p.add_argument("--expected-ms", required=True)
    p.add_argument("--tolerance-ms", required=True)
    p.add_argument("--min-intervals", type=int, default=2)
    for option in ("byte", "step", "modulus"):
        p.add_argument("--" + option, type=int)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    online = (a.index, a.channel, a.mode, a.bitrate, a.wait_timeout, a.duration)
    if a.file is None:
        if not a.session or None in online or not 0 <= a.index <= 255:
            raise MonitorError("在线模式需要完整会话、设备配置、等待及录制时长")
        a.bitrate = bitrate(a.bitrate, BIT_TIMING)
        duration_ns(a.wait_timeout)
        duration_ns(a.duration)
    elif any(v is not None for v in online):
        raise MonitorError("离线模式不接受在线参数")
    rules = dict(
        presence=dict(max_silence_ms=a.max_silence_ms),
        length=dict(dlc=a.dlc),
        period=dict(
            expected_ms=a.expected_ms, tolerance_ms=a.tolerance_ms, min_intervals=a.min_intervals
        ),
    )
    if any(v is not None for v in (a.byte, a.step, a.modulus)):
        rules["counter"] = dict(byte=a.byte, step=a.step, modulus=a.modulus)
    # 在任何管理请求之前共用正式规则校验，不能录完才发现配置无效。
    for kind, opts in rules.items():
        make_rule(kind, a.id, a.frame, **opts)
    a.output = a.output.resolve()
    if a.output.drive.startswith("\\\\"):
        raise MonitorError("输出应为本机新目录")
    return a, rules


def run_cli(*args):
    """只接收单个 JSON。老命令的错误对象在标准错误中。"""
    p = subprocess.run(
        [sys.executable, "-m", "pe_monitor", *map(str, args), "--json"],
        capture_output=True,
        stdin=subprocess.DEVNULL,
    )
    try:
        reply = json.loads(p.stdout or p.stderr)
    except (ValueError, UnicodeError) as exc:
        raise MonitorError("子命令未返回有效 JSON", 1) from exc
    if not isinstance(reply, dict):
        raise MonitorError("子命令未返回对象", 1)
    if args[0] == "status":
        if p.returncode:
            raise MonitorError(reply.get("error", "读取状态失败"), p.returncode)
    else:
        # 子进程码、机器结果与调用的操作必须一致，防止未知终态混入 PASS。
        expected = {
            0: {"wait": "MATCHED", "capture": "CAPTURED", "check": "PASS"}[args[0]],
            4: "NO_MATCH",
            6: "INCONCLUSIVE",
            9: "FAIL",
            10: "INCONCLUSIVE",
        }
        if (
            reply.get("exit_code") != p.returncode
            or reply.get("result") != expected.get(p.returncode, "ERROR")
            or not reply.get("reason")
        ):
            raise MonitorError("子命令退出码与结果不符", 1)
    return reply


def summarize(steps):
    """实验规定启动时限。后续依赖项未执行时不能将其当作合格。"""
    for step in steps.values():
        if step.get("exit_code") == 4:
            return dict(result="FAIL", reason="TARGET_TIMEOUT", exit_code=9)
    for result in ("ERROR", "INCONCLUSIVE", "FAIL"):
        for step in steps.values():
            if step["result"] == result:
                return {k: step[k] for k in ("result", "reason", "exit_code")}
    if not any(step["result"] == "PASS" for step in steps.values()):
        raise MonitorError("没有完成任何检查", 1)
    return dict(result="PASS", reason="WITHIN_RULE", exit_code=0)


def execute(a, rules, report):
    steps = report["steps"]
    key = ["--id", a.id, "--frame", a.frame]
    identity = None
    path = a.file
    if a.session:
        state = run_cli("status")
        keys = ("session_id", "index", "channel", "mode", "bitrate", "state")
        report["device"] = {k: state.get(k) for k in keys}
        if state.get("session_id") != a.session or any(
            state.get(k) != getattr(a, k) for k in ("index", "channel", "mode", "bitrate")
        ):
            raise MonitorError("当前会话或设备与实验要求不符", 8)
        if state["state"] != "Monitoring":
            raise MonitorError(state.get("error") or "采集服务未就绪", 3)
        if (state.get("record") or {}).get("state") in ("Starting", "Recording", "Finalizing"):
            raise MonitorError("已有记录任务", 8)
        wait = steps["wait"] = run_cli(
            "wait", "--session", a.session, *key, "--timeout", a.wait_timeout
        )
        if wait["exit_code"]:
            return
        rec = steps["capture"] = run_cli(
            "capture",
            "--session",
            a.session,
            "--duration",
            a.duration,
            "--output",
            a.output / "record",
        )
        if rec["exit_code"]:
            return
        path = Path(rec["file"])
        identity = (rec["session_id"], rec["record_id"], rec["source_sha256"])
    report["file"] = str(path.resolve())
    for kind, options in rules.items():
        args = [part for k, v in options.items() for part in ("--" + k.replace("_", "-"), v)]
        checked = steps[kind] = run_cli("check", kind, "--file", path, *key, *args)
        if checked["exit_code"] == 6 or checked["result"] == "ERROR":
            return
        current = (checked["session_id"], checked["record_id"], checked["source_sha256"])
        if identity is None:
            identity = current
        if current != identity:
            raise MonitorError("封存文件或任务已改变", 8)
        if checked["reason"] == "TARGET_ABSENT":
            return


def save_result(directory, report):
    tmp = directory / "result.json.tmp"
    with tmp.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")
    tmp.replace(directory / "result.json")


def main():
    report = dict(
        operation="can_smoke",
        result_version=2,
        tool_version=__version__,
        script_version=1,
        firmware=None,
        board=None,
        steps={},
    )
    directory = None
    try:
        a, rules = arguments()
        a.output.mkdir(parents=True, exist_ok=False)
        directory = a.output
        report.update(
            parameters={k: str(v) if isinstance(v, Path) else v for k, v in vars(a).items()},
            rule_source="command_line",
            steps={
                k: dict(result="NOT_RUN", reason="PREREQUISITE")
                for k in ("wait", "capture", *rules)
            },
        )
        if a.file:
            for k in ("wait", "capture"):
                report["steps"][k]["reason"] = "FILE_ONLY"
        execute(a, rules, report)
        report.update(summarize(report["steps"]))
    except MonitorError as exc:
        report.update(result="ERROR", reason=exc.reason, exit_code=exc.code, error=str(exc))
    except KeyboardInterrupt:
        report.update(result="ERROR", reason="INTERRUPTED", exit_code=130)
    except OSError as exc:
        report.update(result="ERROR", reason="FILE_ERROR", exit_code=5, error=str(exc))
    except (KeyError, TypeError, ValueError) as exc:
        report.update(result="ERROR", reason="INVALID_RESPONSE", exit_code=1, error=str(exc))
    if directory:
        try:
            save_result(directory, report)
        except OSError as exc:
            report.update(result="ERROR", reason="FILE_ERROR", exit_code=5, error=str(exc))
    print(json.dumps(report, allow_nan=False))
    return report["exit_code"]


if __name__ == "__main__":
    raise SystemExit(main())
