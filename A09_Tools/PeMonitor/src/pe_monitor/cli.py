"""在线命令只通过本机服务，离线命令不加载 SDK。"""

import argparse
import json
import sqlite3
import subprocess
import sys
import time
from pathlib import Path

from .client import Client
from .config import MonitorError, doctor


def parser():
    p = argparse.ArgumentParser(prog="pe-monitor", description="只读 CAN 监控与记录")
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
    c.add_argument("--profile", required=True)
    c.add_argument("--channel", required=True, type=int, choices=[0, 1])
    c.add_argument("--mode", required=True, choices=["listen", "normal"])
    c.add_argument("--index", type=int, default=0)
    for name in ("disconnect", "stats", "faults", "events"):
        command(name, True)
    m = command("monitor", True)
    m.add_argument("--duration", type=float, default=10)
    m.add_argument("--interval", type=float, default=1)
    m.add_argument("--jsonl", action="store_true")
    for name in ("recent", "frames"):
        r = command(name, True)
        r.add_argument("--seconds", type=float, default=2)
        if name == "recent":
            r.add_argument("--signals")
    r = command("record", True)
    r.add_argument("op", choices=["start", "status", "stop"])
    r.add_argument("--duration", type=float)
    r.add_argument("--record")
    r.add_argument("--notes", default="")
    r.add_argument("--output", type=Path)
    for name in ("analyze", "export", "replay"):
        q = command(name)
        q.add_argument("file", type=Path)
        if name == "replay":
            q.add_argument("--speed", type=float, default=1)
        if name == "export":
            q.add_argument("--format", choices=["csv"], default="csv")
            q.add_argument("--output", type=Path, required=True)
            q.add_argument("--start", type=float, default=0)
            q.add_argument("--end", type=float)
    return p


def run(a):
    cmd = a.action
    if cmd in ("gui", "replay"):
        from .gui.main_window import launch

        return launch(getattr(a, "file", None), getattr(a, "speed", 1))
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
        from .storage.reader import Capture

        with Capture(a.file) as cap:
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
        c.query("hello")
        return c.query("connect", channel=a.channel, mode=a.mode, index=a.index, profile=a.profile)
    args = {"session": a.session}
    if cmd == "monitor":
        if not 0 < a.duration < 1e8 or not 0 < a.interval < 1e8:
            raise MonitorError("时长或间隔无效")
        end = time.monotonic() + a.duration
        seen = False
        while time.monotonic() < end:
            data = c.query("status", **args)
            seen |= any(x["quality"] == "Valid" for x in data["signals"].values())
            emit(data, a.jsonl or a.json)
            time.sleep(max(0, min(a.interval, end - time.monotonic())))
        if not seen:
            raise MonitorError("未观察到有效信号", 4)
        return None
    if cmd in ("recent", "frames"):
        args.update(seconds=a.seconds)
        if getattr(a, "signals", None):
            args["signals"] = a.signals.split(",")
        page = c.query(cmd, **args)
        while page["next_after_seq"] < page["through_seq"]:
            more = c.query(
                cmd,
                **args,
                after_seq=page["next_after_seq"],
                through_seq=page["through_seq"],
                as_of_ns=page["as_of_ns"],
            )
            page["rows"].extend(more["rows"])
            page["next_after_seq"] = more["next_after_seq"]
            page["gap"] = page["gap"] or more["gap"]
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
            value, ensure_ascii=not sys.stdout.isatty(), allow_nan=False, indent=None if compact else 2
        ),
        flush=True,
    )


def main():
    a = parser().parse_args()
    try:
        value = run(a)
        if value is not None:
            emit(value, a.json)
            if isinstance(value, dict) and (
                value.get("record_complete") is False or value.get("state") == "Incomplete"
            ):
                return 6
        return 0
    except KeyboardInterrupt:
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
        print(
            json.dumps({"code": code, "error": str(exc)}, ensure_ascii=not sys.stderr.isatty()),
            file=sys.stderr,
        )
        return code
