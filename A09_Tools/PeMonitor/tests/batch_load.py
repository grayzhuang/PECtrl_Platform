"""X04/X16、接收计时离线试验。各进程只用独立合成源和随机管道。"""

import argparse
import json
import os
import runpy
import sqlite3
import subprocess
import sys
import threading
import time
import uuid
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import win32api
import win32process
from pe_monitor.client import Client
from pe_monitor.protocol import Frame
from pe_monitor.service import ipc
from pe_monitor.service.server import Server
from pe_monitor.storage.recorder import Recorder

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


class Source:
    paused = False

    def __init__(self, rate):
        self.size = rate // 100

    def open(self, **options):
        self.next = time.monotonic()
        return dict(source="synthetic", tick_ns=100000)

    def receive(self, first):
        if self.paused:
            time.sleep(0.003)
            return ()
        self.next += 0.01
        time.sleep(max(0, self.next - time.monotonic()))
        ns = time.monotonic_ns()
        return tuple(
            Frame(
                i,
                ns,
                0,
                320 + (i % 2),
                i.to_bytes(8, "little"),
                8,
                timestamp=100 * ((i - 1) // 2) + (i - 1) % 2 if self.size == 2 else 2 * i,
                valid=True,
            )
            for i in range(first, first + self.size)
        )

    def close(self):
        pass


def check_db(path, rate):
    db = sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)
    try:
        m = json.loads(db.execute("select metadata from session").fetchone()[0])
        n = 0
        for seq, ident, data, tick in db.execute(
            "select seq,can_id,data,timestamp from frames order by seq"
        ):
            assert seq == m["start_seq"] + n and ident == 320 + (seq % 2)
            assert data == seq.to_bytes(8, "little")
            if rate == 200:
                assert tick // 100 == (seq - 1) // 2 and tick % 100 == (1 if ident == 320 else 0)
            else:
                assert tick == seq * 2
            n += 1
        assert n > 0 and n == m["committed_frames"] == m["end_seq"] - m["start_seq"] + 1
        assert m["complete"] and m["queue"]["lost"] == 0
        return n
    finally:
        db.close()


def observe(name, sid, root, mode):
    # 与正式使用一致，界面和合成源分进程，避免 GUI 调度阻塞同一个 Python 解释器。
    assert name.startswith(ipc.endpoint() + "-tx-sim-")
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    from pe_monitor.gui.main_window import C, MainWindow, W

    calls = Counter()

    class Observer(Client):
        def start(self):
            return self.query("hello")

        def query(self, method, **params):
            calls[method] += 1
            return super().query(method, **params)

    app = W.QApplication([])
    start = time.monotonic_ns()
    window = MainWindow(
        client=Observer(name), settings=C.QSettings(str(root / "qt.ini"), C.QSettings.IniFormat)
    )
    window.tabs.setCurrentIndex(1 if mode == "scope" else 3)
    window.aggregate.setChecked(mode == "aggregate")
    window.show()
    request = root / "through.txt"
    try:
        while True:
            app.processEvents()
            if window.feed.cursor and not (root / "attached").exists():
                (root / "attached").touch()
            if request.exists() and window.feed.cursor == int(request.read_text()):
                assert window.sid == sid
                assert window.aggregate.isChecked() == (mode == "aggregate")
                (root / "viewer.json").write_text(
                    json.dumps(
                        dict(
                            offscreen=True, start_ns=start, end_ns=time.monotonic_ns(), calls=calls
                        )
                    )
                )
                (root / "gui.txt").write_text(str(window.feed.cursor))
                break
            time.sleep(0.005)
    finally:
        window.close()


def run(root, rate, seconds, rounds, mode, trace):
    root.mkdir(parents=True, exist_ok=False)
    plan = json.loads((EXAMPLES / "rx-demo.json").read_bytes())
    plan.update(rounds=rounds, duration_ms=seconds * 1000)
    plan["checks"].append(dict(name="len2", kind="length", id=321, frame="std-data", dlc=8))
    if trace:
        plan["rx_trace"] = True
    if rate == 200:
        plan["checks"][0]["max_silence_ms"] = 50
        plan["checks"].append(dict(plan["checks"][0], name="seen2", id=321))
        for ident in (320, 321):
            plan["checks"].append(
                dict(
                    name=f"period{ident}",
                    kind="period",
                    id=ident,
                    frame="std-data",
                    expected_ms=10,
                    tolerance_ms=0.2,
                )
            )
    path = root / "load.json"
    path.write_text(json.dumps(plan))
    source = Source(rate)
    server = Server(lambda: source)
    name = ipc.endpoint() + "-tx-sim-" + uuid.uuid4().hex
    client = Client(name)
    ready = threading.Event()
    listener = threading.Thread(target=ipc.listen, args=(server, name, ready), daemon=True)
    listener.start()
    assert ready.wait(4)
    client.query("hello")
    sid = client.query("connect", **dict(plan["bus"], bitrate=500000))["session_id"]
    child = runpy.run_path(str(EXAMPLES / "tx_smoke.py"))["CHILD"]
    viewer = None
    if mode in ("scope", "aggregate", "raw"):
        viewer = subprocess.Popen(
            [sys.executable, __file__, "--observe", name, sid, str(root), mode],
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
    try:
        if viewer:
            limit = time.monotonic() + 20
            while not (root / "attached").exists():
                assert viewer.poll() is None and time.monotonic() < limit
                time.sleep(0.05)
            time.sleep(1)
        # 每个试验独立进程。只在写线程退出取一次终点，两种设置采用相同边界。
        seals = {}
        write = Recorder._write

        def measured(rec):
            write(rec)
            seals[rec.id] = time.monotonic_ns()

        observer = Client(name)
        times = []
        interval = 0.2 if mode == "status" else 5
        start_ns = time.monotonic_ns()
        start = time.perf_counter()
        cpu = time.process_time_ns()
        scheduled = start + interval
        with patch.object(Recorder, "_write", measured), (root / "cli.json").open("wb") as out:
            proc = subprocess.Popen(
                [
                    sys.executable,
                    "-c",
                    child,
                    name,
                    "",
                    "experiment",
                    "run",
                    "--plan",
                    str(path),
                    "--session",
                    sid,
                    "--condition",
                    f"load-v1/{rate}",
                    "--output",
                    str(root / "run"),
                    "--json",
                ],
                stdout=out,
                creationflags=subprocess.CREATE_NO_WINDOW,
            )
            peak = 0
            handle = win32api.OpenProcess(0x0410, False, proc.pid)
            try:
                while proc.poll() is None:
                    peak = max(
                        peak, win32process.GetProcessMemoryInfo(handle)["PeakWorkingSetSize"]
                    )
                    if mode in ("status", "external") and time.perf_counter() >= scheduled:
                        before = time.monotonic_ns()
                        if mode == "status":
                            assert observer.query("status", session=sid)["session_id"] == sid
                        else:
                            subprocess.run(
                                [sys.executable, "-I", "-S", "-c", "pass"],
                                creationflags=subprocess.CREATE_NO_WINDOW,
                                check=True,
                            )
                        times.append([before, time.monotonic_ns()])
                        scheduled += interval
                    time.sleep(0.005 if mode == "scope" else 0.02)
            finally:
                handle.Close()
        service_cpu = time.process_time_ns() - cpu
        service_peak = win32process.GetProcessMemoryInfo(win32api.GetCurrentProcess())[
            "PeakWorkingSetSize"
        ]
        elapsed = time.perf_counter() - start
        source.paused = True
        time.sleep(0.1)
        reply = json.loads((root / "cli.json").read_bytes())
        assert proc.returncode == reply["exit_code"], reply
        limit = time.monotonic() + 20
        while True:
            state = client.query("status")
            if state["received"] == state["as_of_seq"]:
                break
            assert time.monotonic() < limit
            time.sleep(0.02)
        assert not state["process_queue"]["lost"]
        if viewer:
            tmp = root / "through.tmp"
            tmp.write_text(str(state["received"]))
            tmp.replace(root / "through.txt")
            assert viewer.wait(timeout=30) == 0
        counts = [
            check_db(root / f"run/round{i}/record/capture.sqlite", rate)
            for i in range(1, reply["started"] + 1)
        ]
        result = dict(
            mode=mode,
            trace=trace,
            start_ns=start_ns,
            jobs=times,
            sealed_ns=seals,
            cpu_ns=service_cpu,
            peak_bytes=service_peak,
            exit_code=proc.returncode,
            rate=rate,
            seconds=seconds,
            frames=counts,
            elapsed=elapsed,
            cli_peak=peak,
            gui_seq=int((root / "gui.txt").read_text()) if viewer else None,
            processed=state["as_of_seq"],
            queue=state["process_queue"],
        )
        (root / "measurement.json").write_text(json.dumps(result))
        print(json.dumps(result), flush=True)
        assert reply["exit_code"] == 0 and reply["passed"] == rounds, reply
    finally:
        if viewer and viewer.poll() is None:
            viewer.terminate()
            viewer.wait(timeout=5)
        server.session.stop.set()
        server.session.rx.join(4)
        server.session.process.join(4)
        server.stopping = True
        listener.join(2)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--observe"]:
        observe(sys.argv[2], sys.argv[3], Path(sys.argv[4]), sys.argv[5])
        raise SystemExit(0)
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--rate", type=int, default=5300)
    p.add_argument("--seconds", type=int, default=30)
    p.add_argument("--rounds", type=int, default=3)
    group = p.add_mutually_exclusive_group()
    group.add_argument("--gui", action="store_true")
    group.add_argument(
        "--observer", choices=("none", "aggregate", "raw", "status", "external"), default="none"
    )
    p.add_argument("--trace", action="store_true")
    a = p.parse_args()
    run(a.output.resolve(), a.rate, a.seconds, a.rounds, "scope" if a.gui else a.observer, a.trace)
