"""只运行独立的单帧模拟实验。子进程使用正式 CLI，不接受设备参数或外部管道。"""

import argparse
import json
import sqlite3
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
from unittest.mock import patch

from pe_monitor.config import MonitorError
from pe_monitor.protocol import Frame
from pe_monitor.service import ipc
from pe_monitor.service.server import Server
from pe_monitor.storage.recorder import Recorder
from pe_monitor.tx import load_action

# 子进程先核实一次性管道名，再固定全部请求的去向。丢失应答只在测试侧模拟。
CHILD = r"""
import sys, re
from pe_monitor.service import ipc
from pe_monitor.config import MonitorError
name, fault = sys.argv[1:3]
del sys.argv[1:3]
prefix = ipc.endpoint() + "-tx-sim-"
if not name.startswith(prefix) or not re.fullmatch("[0-9a-f]{32}", name[len(prefix):]):
    raise SystemExit(7)
request = ipc.request
def isolated(msg, unused=None):
    reply = request(msg, name)
    if fault == "lost" and msg["method"] == "tx.commit" and reply["ok"]:
        raise MonitorError("模拟提交后应答丢失", 7)
    return reply
ipc.request = isolated
ipc.endpoint = lambda: name
from pe_monitor.cli import main
raise SystemExit(main())
"""


def cli(name, *args, fault="", timeout=24):
    child = subprocess.run(
        [sys.executable, "-c", CHILD, name, fault, *map(str, args), "--json"],
        stdin=subprocess.DEVNULL,
        capture_output=True,
        timeout=timeout,
    )
    if not child.stdout:
        raise MonitorError("模拟子进程未返回 JSON", 7)
    value = json.loads(child.stdout)
    if child.returncode != value.get("exit_code", 0) or b'"ticket"' in child.stdout:
        raise MonitorError("模拟进程退出码或返回字段异常", 1)
    return value


class Node:
    """独立的应答节点。背景帧携带源序号，逐帧对照只用实际采集区间。"""

    def __init__(self, scenario, load):
        self.scenario = scenario
        self.count = {"idle": 0, "rated": 53, "burst": 265, "slow": 53}[load]
        self.sent = []
        self.expected = {}
        self.reply = None

    def open(self, **opts):
        self.next = time.monotonic()
        return {"source": "synthetic"}

    def receive(self, first):
        if self.reply is not None:
            data, self.reply = self.reply, None
            frames = [Frame(first, time.monotonic_ns(), 0, 1441, data, 7)]
        elif self.count and time.monotonic() >= self.next:
            self.next += self.count / 5300
            ns = time.monotonic_ns()
            frames = [
                Frame(n, ns, 0, 320, n.to_bytes(8, "little"), 8)
                for n in range(first, first + self.count)
            ]
        else:
            time.sleep(0.001)
            return ()
        for frame in frames:
            self.expected[frame.seq] = (frame.ns, frame.can_id, frame.data)
        return frames

    def transmit_one(self, task):
        self.sent.append(task.data)
        if self.scenario == "fixed":
            if task.action.tx_id != 1442 or task.data != b"\xaa\x55":
                raise OSError("固定帧不符")
        else:
            if task.action.tx_id != 1440 or len(task.data) != 6 or task.data[:2] != b"\xa5\x01":
                raise OSError("请求不符")
            if self.scenario != "silent":
                status = 2 if self.scenario == "status" else 0
                self.reply = b"\x5a\x81" + task.data[2:] + bytes([status])
        return 1

    def close(self):
        pass


def compare(node, path):
    db = sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)
    try:
        m = json.loads(db.execute("SELECT metadata FROM session").fetchone()[0])
        n = 0
        for seq, ns, ident, data in db.execute(
            "SELECT seq,ns,can_id,data FROM frames ORDER BY seq"
        ):
            if seq != m["start_seq"] + n or node.expected.get(seq) != (ns, ident, data):
                raise MonitorError(f"记录与源序号 {seq} 不符", 6)
            n += 1
        if not m["complete"] or m["end_seq"] - m["start_seq"] + 1 != n or m["queue"]["lost"]:
            raise MonitorError("采集范围不完整", 6)
        return dict(verified_frames=n, peak=m["queue"]["peak"], lost=m["queue"]["lost"])
    finally:
        db.close()


def experiment(a, root, name, server, node, seals):
    action = server.action
    rounds = 3 if a.scenario == "ok" else 1
    if a.experiment:
        from pe_monitor.experiment import load_plan

        plan = load_plan(a.experiment)
        if plan.source != "synthetic" or not plan.action or plan.action.digest != action.digest:
            raise MonitorError("只允许随包的合成回显动作")
        rounds = plan.rounds
    state = cli(
        name,
        "connect",
        "--channel",
        0,
        "--index",
        0,
        "--mode",
        "normal",
        "--bitrate",
        "500k",
        "--tx-digest",
        action.digest,
        "--tx-limit",
        rounds,
    )
    if state.get("source") != "synthetic":
        raise MonitorError(state.get("error", "模拟会话未建立"), state.get("exit_code", 7))
    session = state["session_id"]
    if a.experiment:
        online = cli(
            name,
            "experiment",
            "run",
            "--plan",
            a.experiment,
            "--session",
            session,
            "--digest",
            action.digest,
            "--slots",
            f"1-{rounds}",
            "--output",
            root / "run",
            "--condition",
            f"sim-v1/{a.scenario}/{a.load}",
            fault=a.scenario,
            timeout=24 * rounds,
        )
        if server.session.rec:
            server.session.rec.thread.join(6)
        verified = cli(
            name,
            "experiment",
            "verify",
            "--dir",
            root / "run",
            "--output",
            root / "review",
            timeout=24 * rounds,
        )
        return dict(online, verified=verified, driver_calls=len(node.sent))
    results = []
    for slot in range(1, rounds + 1):
        out = root / f"round{slot}"
        key = ["--session", session, "--slot", slot]
        online = cli(
            name, "tx", "run", *key, "--digest", action.digest, "--output", out, fault=a.scenario
        )
        # 前台失败后只追查原任务，永不补发。
        if not online.get("task_id"):
            raise MonitorError(online.get("error", "申请失败"), online.get("exit_code", 7))
        deadline = time.monotonic() + 6
        while True:
            task = cli(name, "tx", "status", *key).get("task", {})
            if task.get("task_id") != online["task_id"]:
                raise MonitorError("模拟任务身份变化", 8)
            if task["stage"] == "DONE":
                break
            if time.monotonic() >= deadline:
                raise MonitorError("模拟任务未结束", 7)
            time.sleep(0.1)
        checked = cli(name, "tx", "verify", "--dir", out)
        if len(node.sent) != slot or not task["called"]:
            raise MonitorError("替身收到的调用数不符", 1)
        if a.scenario != "lost" and any(
            online.get(k) != checked.get(k)
            for k in ("reason", "result", "exit_code", "rx", "tx", "first_gap", "source_sha256")
        ):
            raise MonitorError("在线判据与离线证据不一致", 1)
        summary = compare(node, out / "record" / "capture.sqlite")
        summary.update(
            slot=slot,
            task_id=task["task_id"],
            record_id=task["record_id"],
            output=str(out),
            result=online["result"],
            reason=online["reason"],
            exit_code=online["exit_code"],
            verified=checked["result"],
            tag=checked.get("tag"),
            queue_ns=checked.get("queue_ns"),
            driver_ns=checked.get("driver_ns"),
            rx=checked.get("rx"),
            seal_ns=seals.get(task["record_id"]),
        )
        results.append(summary)
        if online["exit_code"] != 0 or online["result"] != "PASS":
            break
    if len({r["tag"] for r in results}) != len(results):
        raise MonitorError("标识重复", 1)
    last = results[-1]
    return dict(
        session_id=session,
        rounds=results,
        calls=len(node.sent),
        result=last["result"],
        reason=last["reason"],
        exit_code=last["exit_code"],
    )


def simulate(a):
    root = a.output.resolve()
    if root.drive.startswith("\\\\"):
        raise MonitorError("仅使用全新的本机目录")
    root.mkdir(parents=True, exist_ok=False)
    file = "bench_mark.json" if a.scenario == "fixed" else "bench_echo.json"
    action = load_action(Path(__file__).with_name(file))
    node = Node(a.scenario, a.load)
    server = Server(lambda: node, action=action)
    name = ipc.endpoint() + "-tx-sim-" + uuid.uuid4().hex
    ready = threading.Event()
    thread = threading.Thread(target=ipc.listen, args=(server, name, ready), daemon=True)
    seals = {}
    original = Recorder.write_tx_event

    def measured(rec, event):
        if a.load == "slow" and event["event"] == "outcome":
            time.sleep(0.15)
        if event["event"] == "seal" and a.scenario == "missing":
            return
        original(rec, event)
        if event["event"] == "seal":
            seals[rec.id] = time.monotonic_ns() - rec.end_ns

    with patch.object(Recorder, "write_tx_event", measured):
        thread.start()
        if not ready.wait(4):
            raise MonitorError("独立模拟管道不可用", 7)
        try:
            return experiment(a, root, name, server, node, seals)
        finally:
            # 仅收尾当前进程的合成源，不使用任何默认客户端。
            s = server.session
            if s:
                s.stop.set()
                s.rx.join(3)
                s.process.join(3)
                if s.rec:
                    s.rec.thread.join(3)
            server.stopping = True
            thread.join(2)


def main():
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--simulate", action="store_true", required=True)
    p.add_argument("--experiment", type=Path)
    p.add_argument(
        "--scenario", choices=["ok", "fixed", "status", "missing", "lost", "silent"], default="ok"
    )
    p.add_argument("--load", choices=["idle", "rated", "burst", "slow"], default="idle")
    p.add_argument("--output", required=True, type=Path)
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    try:
        report = simulate(a)
    except (MonitorError, OSError, ValueError, subprocess.SubprocessError, sqlite3.Error) as err:
        report = dict(
            result="ERROR",
            reason="SIMULATION_ERROR",
            exit_code=getattr(err, "code", 5),
            error=str(err),
        )
    report.update(source="synthetic", scenario=a.scenario, load=a.load)
    print(json.dumps(report, ensure_ascii=not sys.stdout.isatty(), indent=None if a.json else 2))
    return report["exit_code"]


if __name__ == "__main__":
    raise SystemExit(main())
