"""使用独立本机管道验证真实命令行进程。只需基础 wheel，无 Qt、DBC 或 SDK。"""

import argparse
import json
import os
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import win32api
import win32process
from pe_monitor.api import MonitorClient
from pe_monitor.client import Client
from pe_monitor.protocol import Frame
from pe_monitor.service.ipc import endpoint, listen
from pe_monitor.service.server import Server

SCRIPT = Path(__file__).resolve().parents[1] / "examples" / "can_smoke.py"


class Feed:
    opens = 0

    def open(self, **kwargs):
        type(self).opens += 1
        return {"tick_ns": 100000, "source": "synthetic"}

    def receive(self, first):
        time.sleep(0.01)
        return (
            Frame(
                first, time.monotonic_ns(), 0, 320, bytes(7), 7, timestamp=first * 100, valid=True
            ),
        )

    def close(self):
        pass


class MeasuredServer(Server):
    """只在合成试验中量测申请时长和首个可见终态。"""

    def manage(self, method, **params):
        before = time.monotonic_ns()
        result = super().manage(method, **params)
        if method == "record.start":
            self.open_ms = (time.monotonic_ns() - before) / 1e6
            self.terminal_ns = None
        return result

    def query(self, s, method, **params):
        result = super().query(s, method, **params)
        if method == "record.status" and result.get("complete") and self.terminal_ns is None:
            self.terminal_ns = time.monotonic_ns()
        return result


def run(root, seconds):
    root.mkdir(exist_ok=False, parents=True)
    name = endpoint() + "-experiment-" + uuid.uuid4().hex
    # 只有测试子进程使用专用管道。初始化失败直接退出，禁止回退到正常服务。
    (root / "sitecustomize.py").write_text(
        "import os\ntry:\n import pe_monitor.service.ipc as ipc\n"
        f" ipc.endpoint=lambda: {name!r}\n"
        "except BaseException:\n os._exit(78)\n",
        encoding="utf-8",
    )
    env = dict(
        os.environ,
        PYTHONPATH=os.pathsep.join([str(root), os.environ.get("PYTHONPATH", "")]),
        PE_MONITOR_CONFIG=str(root / "test.toml"),
    )
    server = MeasuredServer(Feed)
    ready = threading.Event()
    thread = threading.Thread(target=listen, args=(server, name, ready), daemon=True)
    thread.start()
    assert ready.wait(5)
    owner = Client(name)
    owner.query("hello")
    sid = owner.query("connect", channel=0, mode="listen", index=0, bitrate=500000)["session_id"]

    def call(*args, code=0):
        proc = subprocess.run(
            [sys.executable, *map(str, args), "--json"],
            env=env,
            capture_output=True,
            timeout=seconds + 30,
        )
        assert proc.returncode == code, (proc.returncode, proc.stdout, proc.stderr)
        return json.loads(proc.stdout)

    def experiment(dest, dlc, code, rate="500k"):
        t = time.monotonic()
        data = call(
            SCRIPT,
            "--session",
            sid,
            "--index",
            0,
            "--channel",
            0,
            "--mode",
            "listen",
            "--bitrate",
            rate,
            "--id",
            "0x140",
            "--frame",
            "std-data",
            "--dlc",
            dlc,
            "--duration",
            seconds,
            "--wait-timeout",
            2,
            "--max-silence-ms",
            500,
            "--expected-ms",
            10,
            "--tolerance-ms",
            0,
            "--output",
            root / dest,
            code=code,
        )
        assert data == json.loads((root / dest / "result.json").read_text(encoding="utf-8"))
        assert (
            data["exit_code"] == code and data["result"] == {0: "PASS", 9: "FAIL", 8: "ERROR"}[code]
        )
        print(dest, data["result"], round(time.monotonic() - t, 3), flush=True)
        return data

    try:
        assert call("-m", "pe_monitor", "status")["session_id"] == sid
        experiment("conflict", 7, 8, "250k")
        assert server.session.rec is None
        seen = set()
        observer = MonitorClient.attach(sid, client=Client(name))
        observed = []

        def observe():
            observed.append(
                observer.check(
                    "length", duration=seconds + 1.5, can_id=320, frame="std-data", dlc=7
                )
            )

        peer = threading.Thread(target=observe, daemon=True)
        peer.start()
        for dest, dlc, code in [("first", 7, 0), ("wrong", 8, 9), ("again", 7, 0)]:
            result = experiment(dest, dlc, code)
            steps = result["steps"]
            assert steps["period"]["metrics"] == {"min_ns": 10000000, "max_ns": 10000000}
            assert steps["length"]["exit_code"] == code
            assert steps["wait"]["sample"]["seq"] < steps["capture"]["record_first_seq"]
            rec = steps["capture"]
            seen.add(rec["record_id"])
            print(
                json.dumps(
                    dict(
                        run=dest,
                        frames=rec["frames_saved"],
                        start_ms=server.open_ms,
                        first_match_ms=(
                            steps["wait"]["sample"]["ns"] - steps["wait"]["window"]["start_ns"]
                        )
                        / 1e6,
                        seal_seen_ms=(server.terminal_ns - rec["end_ns"]) / 1e6,
                        after_seal_ms=(time.monotonic_ns() - server.terminal_ns) / 1e6,
                        server_peak_bytes=win32process.GetProcessMemoryInfo(
                            win32api.GetCurrentProcess()
                        )["PeakWorkingSetSize"],
                    )
                ),
                flush=True,
            )
            assert owner.query("status")["session_id"] == sid
        peer.join(5)
        assert len(observed) == 1 and observed[0]["result"] == "PASS"
        assert len(seen) == 3
        assert Feed.opens == 1
        print("VERIFIED", flush=True)
    finally:
        if server.session.record_active():
            server.session.rec.thread.join(seconds + 5)
        owner.query("disconnect", session=sid)
        owner.query("shutdown")
        thread.join(2)
        (root / "sitecustomize.py").unlink()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--seconds", type=float, default=1)
    a = p.parse_args()
    run(a.root.resolve(), a.seconds)
