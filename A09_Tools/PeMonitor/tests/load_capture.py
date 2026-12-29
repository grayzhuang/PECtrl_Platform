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


def observe(name, session, total):
    client = Client(name)
    while True:
        before = time.perf_counter()
        state = client.query("status", session=session)
        print(
            json.dumps(
                [
                    state["received"],
                    state["as_of_seq"],
                    state["process_queue"],
                    round((time.perf_counter() - before) * 1000, 3),
                ]
            ),
            flush=True,
        )
        if (
            state["received"] >= int(total)
            and state["record"]
            and state["record"]["state"] in ("Complete", "Incomplete")
        ):
            return
        time.sleep(1)


def run(profile, root, rate, seconds, raw=False):
    import subprocess

    from pe_monitor.gui.main_window import C, MainWindow, W

    app = W.QApplication([])
    root.mkdir(parents=True, exist_ok=False)
    if raw and profile == DEMO:
        # 缺少解析器时仍可独立生成不带映射的合成流。
        packets = [(320, 8), (321, 4)]
    else:
        prof = load_profile(profile)
        messages = [(i, m.length) for i, m in sorted(prof.messages.items())]
        fast = set(map(int, prof.cfg.get("expiry_ms", {})))
        packets = [x for x in messages if x[0] not in fast] + [
            x for x in messages if x[0] in fast
        ] * 10
    if rate < 100 or seconds < 1 or not packets or min(n for _, n in packets) < 2:
        raise ValueError("压力向量要求每秒至少 100 帧、至少 1 s，报文长度至少 2 字节")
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
                i, length = packets[(seq - 1) % len(packets)]
                payload = bytearray(length)
                payload[-2:] = (seq % 4096).to_bytes(2, "little")
                frames.append(Frame(seq, now, 0, i, bytes(payload), length))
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
    sid = admin.query(
        "connect", profile=None if raw else "test", channel=0, index=0, mode="listen"
    )["session_id"]
    w = MainWindow(
        client=Client(name),
        settings=C.QSettings(str(root / "qt.ini"), C.QSettings.IniFormat),
    )
    w.tabs.setCurrentIndex(1)
    w.show()
    rec = admin.query("record.start", session=sid, output=str(root / "capture"))
    log = (root / "cli.log").open("w")
    cli = subprocess.Popen(
        [sys.executable, __file__, "--observe", name, sid, str(total)],
        stdout=log,
        stderr=log,
        creationflags=subprocess.CREATE_NO_WINDOW,
    )
    start = time.monotonic()
    clock = time.process_time()
    gaps = []
    original = w.scope.append_raw if raw else w.scope.append

    def consume(page):
        if page.get("gap"):
            gaps.append(page["gap"])
        original(page)

    if raw:
        w.scope.append_raw = consume
    else:
        w.scope.append = consume
    enable.set()
    report = 0
    try:
        while not ended.is_set():
            app.processEvents()
            if time.monotonic() - start > seconds + 30:
                raise RuntimeError("超时")
            if cli.poll() is not None and not ended.is_set():
                raise RuntimeError(f"CLI 已退出 {cli.returncode}")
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
        assert w.tabs.currentIndex() == 1 and w.scope.series
        import ctypes

        # PROCESS_MEMORY_COUNTERS 前四个 DWORD 包含结构长度、页错误数及 x64 的峰值工作集。
        counters = (ctypes.c_uint32 * 18)()
        counters[0] = ctypes.sizeof(counters)
        assert ctypes.windll.psapi.GetProcessMemoryInfo(
            ctypes.c_void_p(-1), ctypes.byref(counters), counters[0]
        )
        latencies = [json.loads(line)[3] for line in (root / "cli.log").read_text().splitlines()]
        state = admin.query("status")
        duration = time.monotonic() - start
        result = {
            "raw": raw,
            "peak_rss_bytes": counters[2] + (counters[3] << 32),
            "cli_queries": len(latencies),
            "cli_max_ms": max(latencies),
            "cli_p95_ms": sorted(latencies)[int(len(latencies) * 0.95)],
            "rate": rate,
            "seconds": seconds,
            "duration": duration,
            "cpu_s": time.process_time() - clock,
            "session": state,
            "gui_seq": w.feed.cursor,
            "gui_gaps": gaps,
            "gui_log": w.events.toPlainText(),
        }
        print("end", duration, state["as_of_seq"], state["record"], flush=True)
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
        result["stored_range"] = row
        # 主键唯一，逐行检查来源编号对应的载荷和 ID。
        for seq, i, b, dlc in db.execute("SELECT seq,can_id,data,dlc FROM frames ORDER BY seq"):
            expected_id, n = packets[(seq - 1) % len(packets)]
            assert (
                i == expected_id
                and dlc == n
                and b == bytes(n - 2) + (seq % 4096).to_bytes(2, "little")
            )
    result["verified_frames"] = row[0]
    result["not_saved"] = total - row[0]
    (root / "result.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    assert state["record"]["complete"] and state["record"]["committed_frames"] == total
    assert state["process_queue"]["lost"] == 0 and state["as_of_seq"] == total
    assert row == (total, 1, total)
    assert not gaps, "GUI 历史不连续"
    print("VERIFIED", total, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--profile", type=Path, default=DEMO)
    p.add_argument("--root", type=Path)
    p.add_argument("--seconds", type=int, default=1800)
    p.add_argument("--rate", type=int, default=5300)
    p.add_argument("--raw", action="store_true")
    p.add_argument("--observe", nargs=3)
    args = p.parse_args()
    if args.observe:
        observe(*args.observe)
    else:
        run(args.profile, args.root.resolve(), args.rate, args.seconds, args.raw)
