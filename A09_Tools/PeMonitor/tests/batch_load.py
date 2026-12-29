"""X04/X16 离线压力试验。独立合成源、随机管道、正式 CLI 与可选离屏观察端。"""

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
from pathlib import Path

import win32api
import win32process
from pe_monitor.client import Client
from pe_monitor.protocol import Frame
from pe_monitor.service import ipc
from pe_monitor.service.server import Server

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
            Frame(i, ns, 0, 320 + (i % 2), i.to_bytes(8, "little"), 8, timestamp=2 * i, valid=True)
            for i in range(first, first + self.size)
        )

    def close(self):
        pass


def check_db(path):
    db = sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)
    try:
        m = json.loads(db.execute("select metadata from session").fetchone()[0])
        n = 0
        for seq, ident, data, tick in db.execute(
            "select seq,can_id,data,timestamp from frames order by seq"
        ):
            assert seq == m["start_seq"] + n and ident == 320 + (seq % 2)
            assert data == seq.to_bytes(8, "little") and tick == seq * 2
            n += 1
        assert n > 0 and n == m["committed_frames"] == m["end_seq"] - m["start_seq"] + 1
        assert m["complete"] and m["queue"]["lost"] == 0
        return n
    finally:
        db.close()


def observe(name, sid, root):
    # 与正式使用一致，界面和合成源分进程，避免 GUI 调度阻塞同一个 Python 解释器。
    assert name.startswith(ipc.endpoint() + "-tx-sim-")
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    from pe_monitor.gui.main_window import C, MainWindow, W

    app = W.QApplication([])
    window = MainWindow(
        client=Client(name), settings=C.QSettings(str(root / "qt.ini"), C.QSettings.IniFormat)
    )
    window.tabs.setCurrentIndex(1)
    window.show()
    request = root / "through.txt"
    try:
        while True:
            app.processEvents()
            if window.feed.cursor and not (root / "attached").exists():
                (root / "attached").touch()
            if request.exists() and window.feed.cursor == int(request.read_text()):
                assert window.sid == sid
                (root / "gui.txt").write_text(str(window.feed.cursor))
                break
            time.sleep(0.005)
    finally:
        window.close()


def run(root, rate, seconds, rounds, gui):
    root.mkdir(parents=True, exist_ok=False)
    plan = json.loads((EXAMPLES / "rx-demo.json").read_bytes())
    plan.update(rounds=rounds, duration_ms=seconds * 1000)
    plan["checks"].append(dict(name="len2", kind="length", id=321, frame="std-data", dlc=8))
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
    if gui:
        viewer = subprocess.Popen(
            [sys.executable, __file__, "--observe", name, sid, str(root)],
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
    try:
        if viewer:
            limit = time.monotonic() + 20
            while not (root / "attached").exists():
                assert viewer.poll() is None and time.monotonic() < limit
                time.sleep(0.05)
            time.sleep(1)
        start = time.perf_counter()
        with (root / "cli.json").open("wb") as out:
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
                    time.sleep(0.005 if gui else 0.05)
            finally:
                handle.Close()
        source.paused = True
        time.sleep(0.1)
        elapsed = time.perf_counter() - start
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
            check_db(root / f"run/round{i}/record/capture.sqlite")
            for i in range(1, reply["started"] + 1)
        ]
        print(
            json.dumps(
                dict(
                    rate=rate,
                    seconds=seconds,
                    frames=counts,
                    elapsed=elapsed,
                    cli_peak=peak,
                    gui_seq=int((root / "gui.txt").read_text()) if gui else None,
                    processed=state["as_of_seq"],
                    queue=state["process_queue"],
                )
            ),
            flush=True,
        )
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
        observe(sys.argv[2], sys.argv[3], Path(sys.argv[4]))
        raise SystemExit(0)
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--rate", type=int, default=5300)
    p.add_argument("--seconds", type=int, default=30)
    p.add_argument("--rounds", type=int, default=3)
    p.add_argument("--gui", action="store_true")
    a = p.parse_args()
    run(a.output.resolve(), a.rate, a.seconds, a.rounds, a.gui)
