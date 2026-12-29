"""在线命令只通过本机服务，离线命令不加载 SDK。"""

import argparse
import json
import re
import sqlite3
import subprocess
import sys
import time
from pathlib import Path

from .analysis import TYPES, validate_selector
from .api import Capture, MonitorClient, collect, pages, require_raw
from .checks import OPTIONS
from .client import Client
from .config import MonitorError, doctor


def bitrate(value, available):
    match = re.fullmatch(r"([0-9]{1,12})([km]?)", value.lower())
    if match:
        number = int(match[1]) * {"": 1, "k": 1000, "m": 1000000}[match[2]]
        if number in available:
            return number
    raise MonitorError(f"波特率无效，可选 bit/s {available}")


AUTOMATION = ("capture", "check", "wait")


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise MonitorError(message)


def parser(automation=False):
    # 未知选项由顶层解析器报告。自动化命令的两层解析错误均交给 main 输出 JSON。
    parser_type = Parser if automation else argparse.ArgumentParser
    p = parser_type(prog="pe-monitor", description="只读 CAN 监控与记录")
    subs = p.add_subparsers(dest="action", required=True)

    def command(name, session=False):
        q = subs.add_parser(name)
        q.add_argument("--json", action="store_true")
        if session:
            q.add_argument("--session", required=True)
        return q

    for name in ("doctor", "devices", "gui", "status"):
        command(name)
    command("result").add_argument("id")
    command("service").add_argument("op", choices=["start", "stop", "status", "run"])
    c = command("connect")

    def view(q):
        opt = q.add_mutually_exclusive_group()
        opt.add_argument("--raw", action="store_true")
        opt.add_argument("--profile", metavar="ALIAS")

    def selector(q):
        q.add_argument("--id", dest="ids", action="append", type=lambda text: int(text, 0))
        q.add_argument("--frame", choices=TYPES)

    view(c)
    c.add_argument("--bitrate", help="如 500k、500000 或 1M")
    c.add_argument("--channel", required=True, type=int, choices=[0, 1])
    c.add_argument("--mode", required=True, choices=["listen", "normal"])
    c.add_argument("--index", type=int, default=0)
    selector(command("stats", True))
    for name in ("disconnect", "faults", "events"):
        command(name, True)
    m = command("monitor", True)
    selector(m)
    m.add_argument("--raw", action="store_true")
    m.add_argument("--duration", type=float, default=10)
    m.add_argument("--interval", type=float, default=1)
    m.add_argument("--jsonl", action="store_true")
    r = command("recent", True)
    r.add_argument("--signals")
    r.add_argument("--seconds", type=float, default=2)
    for name in ("discover", "inspect", "frames"):
        r = command(name)
        target = r.add_mutually_exclusive_group(required=True)
        target.add_argument("--session")
        target.add_argument("--file", type=Path)
        selector(r)
        r.add_argument("--seconds", type=float)
        r.add_argument("--start", type=float)
        r.add_argument("--end", type=float)
        if name == "frames":
            r.add_argument("--raw", action="store_true")
            r.add_argument("--from-seq", type=int)
            r.add_argument("--to-seq", type=int)
        else:
            r.add_argument("--duration", type=float)
    w = command("wait", True)
    w.add_argument("--timeout", required=True)
    w.add_argument("--signal")
    w.add_argument("--changed", action="store_true")
    w.add_argument("--id", type=lambda s: int(s, 0))
    w.add_argument("--frame", choices=TYPES)
    cap = command("capture", True)
    cap.add_argument("--duration", required=True)
    cap.add_argument("--timeout")
    cap.add_argument("--output", required=True, type=Path)
    cap.add_argument("--notes", default="")
    cks = command("check")
    cks.add_argument("kind", choices=OPTIONS)
    src = cks.add_mutually_exclusive_group(required=True)
    src.add_argument("--file", type=Path)
    src.add_argument("--session")
    cks.add_argument("--id", required=True, type=lambda s: int(s, 0))
    cks.add_argument("--frame", required=True, choices=TYPES)
    cks.add_argument("--duration")
    for names in OPTIONS.values():
        for name in names:
            cks.add_argument(
                "--" + name.replace("_", "-"), type=str if name.endswith("_ms") else int
            )
    r = command("record", True)
    r.add_argument("op", choices=["start", "status", "stop"])
    r.add_argument("--duration", type=float)
    r.add_argument("--record")
    r.add_argument("--notes", default="")
    r.add_argument("--output", type=Path)
    for name in ("analyze", "export", "replay"):
        q = command(name)
        view(q)
        q.add_argument("file", type=Path)
        if name == "replay":
            q.add_argument("--speed", type=float, default=1)
        if name == "export":
            q.add_argument("--format", choices=["csv"], default="csv")
            q.add_argument("--output", type=Path, required=True)
            q.add_argument("--start", type=float, default=0)
            q.add_argument("--end", type=float)
    return p


def read_window(a):
    opts = {
        key: getattr(a, key)
        for key in ("seconds", "duration", "start", "end", "from_seq", "to_seq")
        if getattr(a, key, None) is not None
    }
    seq = opts.keys() & {"from_seq", "to_seq"}
    if seq and (len(seq) != 2 or len(opts) != 2):
        raise MonitorError("序号查询需要首尾序号，且不能同时指定时间")
    if a.file:
        if opts.keys() & {"seconds", "duration"}:
            raise MonitorError("文件使用 --start 与 --end")
        source = Capture(a.file, "raw" if a.action != "frames" or a.raw else None)
    else:
        if opts.keys() & {"start", "end"}:
            raise MonitorError("在线使用 --seconds 或 --duration")
        source = MonitorClient.attach(
            a.session, "raw" if a.action != "frames" or a.raw else None, client=Client()
        )
    with source:
        return getattr(source, a.action)(ids=a.ids, frame=a.frame, **opts)


def observe(a, c):
    if not 0 < a.duration < 1e8 or not 0 < a.interval < 1e8:
        raise MonitorError("时长或间隔无效")
    validate_selector(a.ids, a.frame)
    args = {"session": a.session}
    initial = c.query("status", **args)
    raw = bool(a.raw or initial.get("raw") or a.ids or a.frame)
    if raw:
        require_raw(c)
    cursor = initial["as_of_seq"]
    deadline = initial["host_ns"] + round(a.duration * 1e9)
    seen = False
    gap = None
    while True:
        wait = (deadline - time.monotonic_ns()) / 1e9
        time.sleep(max(0, min(a.interval, 0.5 if raw else a.interval, wait)))
        data = c.query("status", **args)
        if data["state"] == "Error":
            raise MonitorError(data["error"], 3)
        if raw:
            count = 0
            for p in pages(
                c,
                "frames",
                **args,
                after_seq=cursor,
                through_seq=data["as_of_seq"],
                by_seq=True,
                ids=a.ids,
                frame=a.frame,
                raw=True,
            ):
                gap = gap or p["gap"]
                count += sum(f["ns"] <= deadline for f in p["rows"])
                cursor = p["next_after_seq"]
            seen |= count > 0
            data.update(matched=count, gap=gap)
        else:
            seen |= any(x["quality"] == "Valid" for x in data["signals"].values())
        if a.jsonl or not a.json:
            emit(data, a.jsonl)
        if data["host_ns"] >= deadline:
            break
    result = {
        "operation": "monitor",
        "result_version": 2,
        "terminal": True,
        "seen": seen,
        "gap": gap,
        "reason": "HISTORY_GAP" if gap else "OBSERVED" if seen else "NO_DATA",
        "exit_code": 10 if gap else 0 if seen else 4,
        "status": data,
    }
    return result


def run(a):
    cmd = a.action
    if cmd == "check":
        if a.session is not None and a.duration is None:
            raise MonitorError("在线检查须指定 --duration")
        options = {
            k: v for names in OPTIONS.values() for k in names if (v := getattr(a, k)) is not None
        }
        if a.file is not None:
            if a.duration is not None:
                raise MonitorError("文件检查使用整个记录")
            with Capture.open(a.file, view="raw") as source:
                return source.check(a.kind, can_id=a.id, frame=a.frame, **options)
        with MonitorClient.attach(a.session, client=Client()) as source:
            return source.check(a.kind, can_id=a.id, frame=a.frame, duration=a.duration, **options)
    if cmd == "wait":
        with MonitorClient.attach(a.session, client=Client()) as source:
            return source.wait(
                timeout=a.timeout, can_id=a.id, frame=a.frame, signal=a.signal, changed=a.changed
            )
    if cmd == "capture":
        from .capture import capture_record

        return capture_record(
            Client(), a.session, a.output, a.duration, timeout=a.timeout, notes=a.notes
        )

    if cmd in ("discover", "inspect", "frames"):
        return read_window(a)
    view = "raw" if getattr(a, "raw", False) else getattr(a, "profile", None)
    if cmd in ("gui", "replay"):
        try:
            from .gui.main_window import launch
        except ModuleNotFoundError as exc:
            if exc.name.split(".")[0] not in {"PySide6", "pyqtgraph", "numpy"}:
                raise
            raise MonitorError("图形功能需要安装 pe-monitor[gui]") from exc

        return launch(getattr(a, "file", None), getattr(a, "speed", 1), view)
    if cmd == "doctor":
        return doctor()
    if cmd == "devices":
        text = subprocess.check_output(
            [
                "powershell.exe",
                "-NoProfile",
                "-NonInteractive",
                "-Command",
                (
                    "[Console]::OutputEncoding=[Text.Encoding]::UTF8; Get-PnpDevice -PresentOnly -ErrorAction Stop "
                    "| Where-Object FriendlyName -Match 'USBCAN|ZLG' | Select-Object Status,FriendlyName | ConvertTo-Json"
                ),
            ],
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        data = json.loads(text.decode("utf-8-sig")) if text.strip() else []
        return data if isinstance(data, list) else [data]
    if cmd in ("analyze", "export"):
        with Capture(a.file, view) as cap:
            return cap.analyze() if cmd == "analyze" else cap.export_csv(a.output, a.start, a.end)
    c = Client()
    if cmd == "service":
        if a.op == "run":
            from .service.ipc import listen
            from .service.server import Server

            return listen(Server())
        if a.op == "start":
            return c.start()
        c.query("hello")
        return c.query("shutdown" if a.op == "stop" else "status")
    if cmd == "status":
        return c.query("status")
    if cmd == "result":
        return c.query("request.status", id=a.id)
    if cmd == "connect":
        caps = require_raw(c)
        extra = {}
        if a.bitrate is not None:
            extra["bitrate"] = bitrate(a.bitrate, caps["bitrates"])
        return c.query(
            "connect",
            channel=a.channel,
            mode=a.mode,
            index=a.index,
            profile=a.profile,
            **extra,
        )
    args = {"session": a.session}
    if cmd == "stats" and (a.ids or a.frame):
        require_raw(c)
        args.update(ids=a.ids, frame=a.frame)
    if cmd == "monitor":
        return observe(a, c)
    if cmd == "recent":
        args.update(seconds=a.seconds)
        if a.signals:
            args["signals"] = a.signals.split(",")
        page = collect(pages(c, cmd, **args))
        if not page["rows"]:
            raise MonitorError("时间窗内无数据", 4)
        return page
    if cmd in ("record", "disconnect"):
        c.query("hello")
    if cmd == "record":
        cmd += "." + a.op
        if a.op == "start":
            if not a.output:
                raise MonitorError("缺少 --output")
            args.update(output=str(a.output.resolve()), duration=a.duration, notes=a.notes)
        if a.op == "stop":
            if not a.record:
                raise MonitorError("缺少 --record")
            args.update(record_id=a.record)
    return c.query(cmd, **args)


def emit(value, compact):
    print(
        json.dumps(
            value,
            ensure_ascii=not sys.stdout.isatty(),
            allow_nan=False,
            indent=None if compact else 2,
        ),
        flush=True,
    )


def main():
    auto = len(sys.argv) > 1 and sys.argv[1] in AUTOMATION
    try:
        a = parser(automation=auto).parse_args()
        value = run(a)
        if value is not None:
            if a.action in ("frames", "inspect", "discover"):
                empty = not (value["rows"] if a.action == "frames" else value["counts"]["matched"])
                incomplete = value.get("record_complete") is False
                limited = (
                    value.get("statistics_complete") is False
                    or value.get("gap")
                    or value.get("truncated")
                )
                if value.get("window", {}).get("interrupted"):
                    code, reason = 3, "DEVICE_ERROR"
                elif incomplete:
                    code, reason = 6, "INCOMPLETE"
                elif limited:
                    code, reason = 10, "INSUFFICIENT_COVERAGE"
                elif empty:
                    code, reason = 4, "NO_DATA"
                else:
                    code, reason = 0, "OBSERVED"
                value.update(exit_code=code, reason=reason)
            emit(value, a.json or getattr(a, "jsonl", False))
            if auto or a.action in ("frames", "inspect", "discover", "monitor"):
                return value["exit_code"]
            if isinstance(value, dict) and (
                value.get("record_complete") is False or value.get("state") == "Incomplete"
            ):
                return 6
        return 0
    except KeyboardInterrupt:
        if auto:
            emit(
                dict(
                    operation=sys.argv[1],
                    result_version=2,
                    result="ERROR",
                    reason="INTERRUPTED",
                    exit_code=130,
                ),
                True,
            )
        return 130
    except (
        MonitorError,
        OSError,
        sqlite3.Error,
        KeyError,
        ValueError,
        subprocess.SubprocessError,
    ) as exc:
        code = getattr(
            exc,
            "code",
            5
            if isinstance(exc, (OSError, sqlite3.Error))
            else 2
            if isinstance(exc, (ValueError, KeyError))
            else 1,
        )
        if auto:
            emit(
                dict(
                    getattr(exc, "details", {}),
                    operation=sys.argv[1],
                    result_version=2,
                    result="ERROR",
                    exit_code=code,
                    reason=getattr(exc, "reason", "FILE_ERROR" if code == 5 else "ERROR"),
                    error=str(exc),
                ),
                True,
            )
            return code
        print(
            json.dumps(
                {
                    **getattr(exc, "details", {}),
                    "code": code,
                    "error": str(exc),
                    "reason": getattr(exc, "reason", "ERROR"),
                },
                ensure_ascii=not sys.stderr.isatty(),
            ),
            file=sys.stderr,
        )
        return code
