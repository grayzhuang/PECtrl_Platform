"""独立压力入口。仅使用合成序列和一次性命名管道，永不打开硬件。"""

import argparse
import json
import sqlite3
import sys
import threading
import time
import uuid
from pathlib import Path

from pe_monitor.client import Client
from pe_monitor.config import DEMO
from pe_monitor.protocol import Frame, load_profile
from pe_monitor.service.ipc import endpoint, listen
from pe_monitor.service.server import Server


def observe(name, session):
    client = Client(name)
    while True:
        state = client.query("status", session=session)
        print(json.dumps([state["received"], state["as_of_seq"], state["process_queue"]]), flush=True)
        if state["record"] and state["record"]["state"] in ("Complete", "Incomplete"):
            return
        time.sleep(1)


def run(profile, root, rate, seconds):
    import subprocess

    from pe_monitor.gui.main_window import C, MainWindow, W

    app = W.QApplication([])
    root.mkdir(parents=True, exist_ok=False)
    prof = load_profile(profile)
    packets = sorted(prof.messages.items())
    # 用周期短的报文作为高频流，同时测试长周期状态、反馈及复用信号。
    packets = [x for x in packets if x[0] not in [int(k) for k in prof.cfg.get("expiry_ms", {})]] + [
        x for x in packets if x[0] in [int(k) for k in prof.cfg.get("expiry_ms", {})]
    ] * 10
    total = rate * seconds
    enable = threading.Event()
    ended = threading.Event()

    class Source:
        def open(self, **kwargs):
            self.begin = None
            return {"source": "synthetic"}

        def receive(self, first):
            if not enable.is_set() or first > total:
                if first > total:
                    ended.set()
                time.sleep(0.002)
                return ()
            if self.begin is None:
                self.begin = time.monotonic()
            count = min(rate // 100, total - first + 1)
            delay = self.begin + (first - 1 + count) / rate - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            now = time.monotonic_ns()
            frames = []
            for seq in range(first, first + count):
                i, m = packets[(seq - 1) % len(packets)]
                payload = bytearray(m.length)
                payload[-2:] = (seq % 4096).to_bytes(2, "little")
                frames.append(Frame(seq, now, 0, i, bytes(payload), m.length))
            return tuple(frames)

        def close(self):
            pass

    server = Server(Source, lambda key: profile)
    name = endpoint() + "-load-" + uuid.uuid4().hex
    ready = threading.Event()
    thread = threading.Thread(target=listen, args=(server, name, ready), daemon=True)
    thread.start()
    assert ready.wait(3)
    admin = Client(name)
    admin.query("hello")
    sid = admin.query("connect", profile="test", channel=0, index=0, mode="listen")["session_id"]
    w = MainWindow(
        client=Client(name), settings=C.QSettings(str(root / "qt.ini"), C.QSettings.IniFormat)
    )
    w.tabs.setCurrentIndex(1)
    w.show()
    rec = admin.query("record.start", session=sid, output=str(root / "capture"))
    log = (root / "cli.log").open("w")
    cli = subprocess.Popen(
        [sys.executable, __file__, "--observe", name, sid],
        stdout=log,
        stderr=log,
        creationflags=subprocess.CREATE_NO_WINDOW,
    )
    start = time.monotonic()
    clock = time.process_time()
    enable.set()
    report = 0
    try:
        while not ended.is_set():
            app.processEvents()
            if time.monotonic() - start > seconds + 30:
                raise RuntimeError("超时")
            if cli.poll() is not None:
                raise RuntimeError("CLI 已退出")
            if time.monotonic() - start >= report:
                s = admin.query("status", session=sid)
                print(
                    round(time.monotonic() - start, 2),
                    s["received"],
                    s["process_queue"],
                    s["record"]["queue"],
                    w.feed.cursor,
                    w.events.toPlainText()[-180:],
                    flush=True,
                )
                report += 30
            time.sleep(0.002)
        admin.query("record.stop", session=sid, record_id=rec["record_id"])
        while server.session.record_active() or w.feed.cursor != total:
            app.processEvents()
            if time.monotonic() - start > seconds + 30:
                raise RuntimeError("收尾超时")
            time.sleep(0.005)
        assert cli.wait(timeout=6) == 0
        assert w.sid == sid and w.feed.cursor == total
        state = admin.query("status")
        duration = time.monotonic() - start
        result = {
            "rate": rate,
            "seconds": seconds,
            "duration": duration,
            "cpu_s": time.process_time() - clock,
            "session": state,
            "gui_seq": w.feed.cursor,
            "gui_log": w.events.toPlainText(),
        }
        print("end", duration, state["as_of_seq"], state["record"], flush=True)
        assert state["record"]["complete"] and state["record"]["committed_frames"] == total
        assert state["process_queue"]["lost"] == 0 and state["as_of_seq"] == total
    finally:
        w.close()
        if cli.poll() is None:
            cli.terminate()
        log.close()
        if server.session.record_active():
            admin.query("record.stop", session=sid, record_id=rec["record_id"])
            server.session.rec.thread.join(5)
        admin.query("disconnect", session=sid)
        admin.query("shutdown")
        thread.join(2)
    dbpath = root / "capture" / "capture.sqlite"
    result["size_bytes"] = dbpath.stat().st_size
    with sqlite3.connect(dbpath) as db:
        row = db.execute("SELECT count(*),min(seq),max(seq) FROM frames").fetchone()
        assert row == (total, 1, total)
        # 主键唯一，逐行检查来源编号对应的载荷和 ID。
        for seq, i, b in db.execute("SELECT seq,can_id,data FROM frames ORDER BY seq"):
            assert (
                i == packets[(seq - 1) % len(packets)][0]
                and int.from_bytes(b[-2:], "little") == seq % 4096
            )
    (root / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print("VERIFIED", total, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--profile", type=Path, default=DEMO)
    p.add_argument("--root", type=Path)
    p.add_argument("--seconds", type=int, default=1800)
    p.add_argument("--rate", type=int, default=5300)
    p.add_argument("--observe", nargs=2)
    args = p.parse_args()
    if args.observe:
        observe(*args.observe)
    else:
        run(args.profile, args.root.resolve(), args.rate, args.seconds)
