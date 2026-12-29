"""独立的总线替身与手写 ABI、时序、归属反例。"""

import hashlib
import json
import shutil
import sqlite3
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from conftest import Synthetic, until
from test_core import FakeSdk
from pe_monitor.cli import run_tx
from pe_monitor.client import Client
from pe_monitor.config import MonitorError
from pe_monitor.core import tx
from pe_monitor.hardware import zlg_vci as hw
from pe_monitor.protocol import Frame
from pe_monitor.service import ipc
from pe_monitor.service.server import Server
from pe_monitor.storage.recorder import Recorder
from pe_monitor.tx import load_action, verify_tx

EXAMPLES = Path(__file__).parents[1] / "examples"
ECHO = load_action(EXAMPLES / "bench_echo.json")
FIXED = load_action(EXAMPLES / "bench_mark.json")
CONNECT = dict(channel=0, index=0, mode="normal", bitrate=500000, tx_digest=ECHO.digest)


class Node(Synthetic):
    def __init__(self):
        super().__init__()
        self.calls = []
        self.response = None
        self.block = threading.Event()
        self.block.set()
        self.return_value = 1

    def transmit_one(self, task):
        self.calls.append((threading.current_thread(), task.data))
        if not self.block.wait(4):
            raise TimeoutError()
        self.response = b"\x5a\x81" + task.data[2:] + b"\0"
        if isinstance(self.return_value, Exception):
            raise self.return_value
        return self.return_value

    def receive(self, first):
        if self.response:
            data, self.response = self.response, None
            return (Frame(first, time.monotonic_ns(), 0, 1441, data, 7),)
        return super().receive(first)


@pytest.fixture
def bench(monkeypatch, tmp_path):
    node = Node()
    srv = Server(lambda: node, action=ECHO)

    def request(msg, name=None):
        return srv.dispatch(msg)

    monkeypatch.setattr(ipc, "request", request)
    c = Client()
    c.query("hello")

    def start(limit=1):
        session = c.query("connect", **CONNECT, tx_limit=limit)["session_id"]
        return NS(op="run", session=session, slot=1, digest=ECHO.digest, output=tmp_path / "run")

    yield srv, node, c, start
    node.block.set()
    if srv.session:
        srv.session.stop.set()
        srv.session.rx.join(4)
        srv.session.process.join(4)
        if srv.session.rec:
            srv.session.rec.thread.join(4)


@pytest.mark.parametrize("rate", list(hw.BIT_TIMING))
def test_exact_device_and_packet(monkeypatch, rate):
    sdk = FakeSdk(1)
    sdk.VCI_InitCAN = lambda *args: 1
    sent = []

    def single(dev, index, channel, packet, count):
        sent.append((dev, index, channel, bytes(packet._obj), count))
        return 1

    sdk.VCI_Transmit = single
    monkeypatch.setattr(hw, "load_sdk", lambda: sdk)
    spec = replace(FIXED, bitrate=rate, channel=1)
    driver = hw.ZlgCanSource()
    driver.open(1, "normal", 0, rate, action=spec)
    task = tx.TxTask(tx.Grant(spec, 1, "service"), 1, "sid")
    with pytest.raises(OSError):
        driver.transmit_one(task)
    task.stage = "IN_FLIGHT"
    assert driver.transmit_one(task) == 1
    driver.close()
    assert sent == [
        (4, 0, 1, bytes.fromhex("a2050000 00000000 00 01 00 00 02 aa55 000000000000 000000"), 1)
    ]


def test_read_only_and_mismatch(bench, tmp_path, monkeypatch):
    srv, node, c, start = bench
    for change in (
        dict(channel=1),
        dict(bitrate=1000000),
        dict(index=1),
        dict(tx_digest="stale"),
        dict(mode="listen"),
        dict(tx_limit=0),
        dict(tx_limit=17),
        dict(tx_limit=True),
    ):
        with pytest.raises(MonitorError):
            c.query("connect", **{**CONNECT, **change})
        assert not srv.session
    ordinary = {k: v for k, v in CONNECT.items() if k != "tx_digest"}
    sid = c.query("connect", **ordinary)["session_id"]
    with pytest.raises(MonitorError):
        c.query("tx.prepare", session=sid, slot=1, digest=ECHO.digest, output=str(tmp_path))
    c.query("disconnect", session=sid)
    a = start(16)
    with pytest.raises(MonitorError):
        c.query(
            "tx.prepare",
            session=a.session,
            slot=1,
            digest=ECHO.digest,
            output=str(tmp_path),
            data="BB",
        )
    with pytest.raises(MonitorError):
        c.query("tx.prepare", session=a.session, slot=2, digest=ECHO.digest, output=str(tmp_path))
    c.query("disconnect", session=a.session)
    with pytest.raises(MonitorError):
        start()
    assert not node.calls
    monkeypatch.setattr(
        srv, "query", lambda *args, **kw: {"session": a.session, "capabilities": {"raw": True}}
    )
    with pytest.raises(MonitorError) as err:
        run_tx(a)
    assert err.value.code == 8 and not a.output.exists()


def test_deadlines_and_cancel(monkeypatch):
    clock = NS(ns=0)
    monkeypatch.setattr(tx, "time", NS(monotonic_ns=lambda: clock.ns))
    g = tx.Grant(ECHO, 3, "service")
    g.open()
    assert g.expires == 60_000_000_000
    clock.ns = 59_000_000_000
    assert g.summary()["enabled"]
    clock.ns += 1
    assert not g.summary()["enabled"]
    for start in (0, 59_100_000_000):
        limit = min(start + 1_000_000_000, 60_000_000_000)
        for delta in (-1, 0, 1):
            g.closed = False
            r = NS(
                start_ns=start,
                intent_ready=True,
                state="Recording",
                error=None,
                stop=threading.Event(),
                queue=NS(lost=0),
                id="r",
                thread=threading.current_thread(),
                path="dir",
                export_error=None,
            )
            s = NS(rec=r, error=None, stop=threading.Event(), state="Monitoring", received=40)
            t = tx.TxTask(g, 1, "sid")
            t.rec = r
            t.step(s, start + 99_999_999)
            assert t.stage == "PREPARING"
            t.step(s, start + 100_000_000)
            assert t.stage == "READY"
            clock.ns = limit - 1
            t.commit(t.ticket)
            attempt = t.step(s, limit + delta)
            if delta < 0:
                assert attempt == (limit - 1, 40)
                assert t.cancel()["cancel_result"] == "ALREADY_COMMITTED"
            else:
                assert attempt is None and t.outcome["called"] is False and g.closed
    for fault in ("pending_cancel", "no_intent", "overflow", "usb"):
        t = tx.TxTask(g, 1, "sid")
        t.rec = r
        t.stage = "PENDING"
        if fault == "pending_cancel":
            assert t.cancel()["cancel_result"] == "CANCELLED_BEFORE_CALL"
        r.intent_ready = fault != "no_intent"
        r.queue.lost = int(fault == "overflow")
        s.error = "拔出" if fault == "usb" else None
        assert t.step(s, limit - 1) is None and t.outcome["calls"] == 0


def test_single_owner_and_idempotency(bench, tmp_path):
    srv, node, c, start = bench
    a = start(3)
    node.block.clear()
    key = dict(session=a.session, slot=1)

    def msg(rid, method, **p):
        return dict(
            service_id=srv.id, version=1, request_id=rid, method=method, params={**key, **p}
        )

    proposals = [
        msg(str(i), "tx.prepare", digest=ECHO.digest, output=str(tmp_path)) for i in range(2)
    ]
    with ThreadPoolExecutor(2) as pool:
        replies = list(pool.map(srv.dispatch, proposals))
    assert sum(x["ok"] for x in replies) == 1
    k = next(i for i, x in enumerate(replies) if x["ok"])
    assert replies[1 - k]["code"] == 8
    job = replies[k]["result"]
    ticket = job["ticket"]
    assert ticket not in str(srv.dispatch(proposals[k])) + str(c.query("request.status", id=str(k)))
    until(lambda: c.query("tx.status", **key)["stage"] == "READY")
    commit = msg("commit", "tx.commit", task=job["task_id"], ticket=ticket)
    assert srv.dispatch(commit)["ok"]
    until(lambda: node.calls)
    assert srv.dispatch(commit)["ok"]
    assert ticket not in str(srv.cache) + str(c.query("status")) + str(c.query("tx.status", **key))
    for method, params in (
        ("record.start", dict(output=str(tmp_path / "side"))),
        ("disconnect", {}),
        ("record.stop", dict(record_id=job["record_id"])),
        ("shutdown", {}),
    ):
        with pytest.raises(MonitorError) as err:
            c.query(method, session=a.session, **params)
        assert err.value.code == 8
    assert c.query("tx.cancel", **key, task=job["task_id"])["cancel_result"] == "ALREADY_COMMITTED"
    for i in range(129):
        assert not srv.dispatch(msg("bad" + str(i), "tx.cancel", task="old"))["ok"]
    assert not srv.dispatch(commit)["ok"] and not srv.dispatch(proposals[k])["ok"]
    node.block.set()
    until(lambda: c.query("tx.status", **key)["stage"] == "DONE")
    assert len(node.calls) == 1 and node.calls[0][0] is srv.session.rx
    assert ticket.encode() not in b"".join(f.read_bytes() for f in (tmp_path / "record").iterdir())
    assert verify_tx(tmp_path)["result"] == "PASS"


def test_file_binding(bench, tmp_path):
    srv, node, c, start = bench
    a = start()
    final = run_tx(a)
    assert final["result"] == "PASS", final
    root = a.output / "record"
    (root / "metadata.json").unlink()
    (a.output / "result.json").write_text("{}", encoding="utf-8")
    checked = verify_tx(a.output)
    assert checked["result"] == "PASS" and not checked["metadata_present"]
    # 单独重建提前结束但行数完整的测试副本，避免只触发旧摘要不符。
    short = tmp_path / "short"
    shutil.copytree(root, short / "record")
    file = short / "record" / "capture.sqlite"
    db = sqlite3.connect(file)
    m = json.loads(db.execute("SELECT metadata FROM session").fetchone()[0])
    m["end_ns"] = m["deadline_ns"] - 1
    db.execute("UPDATE session SET metadata=?", (json.dumps(m),))
    db.commit()
    db.close()
    short_log = short / "record" / "tx.jsonl"
    lines = short_log.read_bytes().splitlines(keepends=True)
    seal = json.loads(lines[-1])
    seal["source_sha256"] = hashlib.sha256(file.read_bytes()).hexdigest()
    short_log.write_bytes(lines[0] + lines[1] + json.dumps(seal).encode() + b"\n")
    assert verify_tx(short)["exit_code"] == 10
    file.write_bytes(b"not sqlite")
    with pytest.raises(sqlite3.DatabaseError):
        verify_tx(short)
    log = root / "tx.jsonl"
    raw = log.read_bytes()
    events = raw.splitlines(keepends=True)
    for data in (events[:1], events[:2], events + [events[-1]], events[1:], events[::-1]):
        log.write_bytes(b"".join(data))
        assert verify_tx(a.output)["exit_code"] == 6
    for i, key in ((0, "task_id"), (1, "record_id"), (2, "source_sha256")):
        records = [json.loads(x) for x in events]
        records[i][key] = "other"
        log.write_text("".join(json.dumps(e) + "\n" for e in records), encoding="utf-8")
        assert verify_tx(a.output)["exit_code"] == 6
    log.write_bytes(raw)
    db = sqlite3.connect(root / "capture.sqlite")
    assert not db.execute("SELECT 1 FROM frames WHERE can_id=1440").fetchone()
    assert (
        db.execute(
            "DELETE FROM frames WHERE seq=(select min(seq) from frames where can_id=320)"
        ).rowcount
        == 1
    )
    db.commit()
    db.close()
    assert verify_tx(a.output)["exit_code"] == 6


@pytest.mark.parametrize("failure", ["intent", "outcome", "seal"])
def test_full_disk(monkeypatch, bench, failure):
    srv, node, c, start = bench
    original = Recorder.write_tx_event

    def write(rec, event):
        if event["event"] == failure:
            raise OSError("disk full")
        original(rec, event)

    monkeypatch.setattr(Recorder, "write_tx_event", write)
    a = start(3)
    result = run_tx(a)
    assert result["exit_code"] == 5, result
    assert len(node.calls) == int(failure != "intent") and not c.query("status")["tx"]["enabled"]
    assert verify_tx(a.output)["exit_code"] == 6


@pytest.mark.parametrize("ret", [0, 0xFFFFFFFF, 2, OSError("设备断开")])
def test_driver_error(bench, ret):
    srv, node, c, start = bench
    node.return_value = ret
    a = start(3)
    result = run_tx(a)
    assert result["exit_code"] == 3 and result["reason"] == "DRIVER_ERROR", result
    assert len(node.calls) == 1 and not c.query("status")["tx"]["enabled"]


@pytest.mark.parametrize("where", ["before", "after", "lost_prepare", "lost_commit"])
def test_lost_reply(bench, monkeypatch, where):
    srv, node, c, start = bench
    a = start()

    def simulate(req, name):
        method = req["method"]
        if method == "tx.commit" and where == "before":
            raise KeyboardInterrupt
        reply = srv.dispatch(req)
        if method == "tx.commit" and where == "after":
            raise KeyboardInterrupt
        if (method == "tx.commit" and where == "lost_commit") or (
            method == "tx.prepare" and where == "lost_prepare"
        ):
            raise MonitorError("reply lost", 7)
        return reply

    monkeypatch.setattr(ipc, "request", simulate)
    result = run_tx(a)
    assert result["exit_code"] == (7 if where.startswith("lost") else 130), result
    assert "ticket" not in json.dumps(result)
    if where == "before":
        assert result["cancel"] == "CANCELLED_BEFORE_CALL"
    until(lambda: c.query("tx.status", session=a.session, slot=1)["stage"] == "DONE")
    task = c.query("tx.status", session=a.session, slot=1)
    assert task["called"] == bool(node.calls)
    assert len(node.calls) <= 1
    if where != "after":
        assert len(node.calls) == int(where == "lost_commit")
    assert "ticket" not in str(c.query("request.status", id=result["prepare_request_id"]))
    if where == "lost_commit":
        assert result["unconfirmed"] and "task" not in result


def test_other_record_and_explicit_cancel(bench, tmp_path):
    srv, node, c, start = bench
    a = start(3)
    key = dict(session=a.session, slot=1)
    rec = c.query("record.start", session=a.session, output=str(tmp_path / "rx"))
    until(lambda: srv.session.rec.state == "Recording")
    with pytest.raises(MonitorError) as err:
        c.query("tx.prepare", **key, digest=ECHO.digest, output=str(tmp_path))
    assert err.value.code == 8 and c.query("status")["tx"]["next_slot"] == 1
    c.query("record.stop", session=a.session, record_id=rec["record_id"])
    until(lambda: not srv.session.record_active())
    assert not (tmp_path / "rx" / "tx.jsonl").exists()
    job = c.query("tx.prepare", **key, digest=ECHO.digest, output=str(tmp_path))
    until(lambda: c.query("tx.status", **key)["stage"] == "READY")
    for wrong in (
        dict(task="old", ticket=job["ticket"]),
        dict(task=job["task_id"], ticket="wrong"),
    ):
        with pytest.raises(MonitorError):
            c.query("tx.commit", **key, **wrong)
    other = Client()
    other.query("hello")
    res = other.query("tx.cancel", **key, task=job["task_id"])
    assert res["cancel_result"] == "CANCELLED_BEFORE_CALL" and res["remaining"] == 0
    with pytest.raises(MonitorError):
        c.query("tx.commit", **key, task=job["task_id"], ticket=job["ticket"])
    until(lambda: not srv.session.record_active())
    report = verify_tx(tmp_path)
    assert (report["reason"], report["exit_code"]) == ("CANCELLED_BEFORE_CALL", 8)
    assert report["tx"]["disposition"] == "NOT_CALLED" and not node.calls


@pytest.mark.parametrize("fault", ["usb", "overflow"])
@pytest.mark.parametrize("after", [True, False])
def test_capture_failure(bench, fault, after):
    srv, node, c, start = bench
    a = start(3)
    node.block.clear()
    with ThreadPoolExecutor(1) as pool:
        future = pool.submit(run_tx, a)
        try:
            until(lambda: bool(node.calls) if after else srv.session.rec is not None)
            if fault == "usb":
                node.fail = True
            else:
                srv.session.rec.queue.capacity = 0
        finally:
            node.block.set()
        reply = future.result(5)
    assert len(node.calls) == int(after)
    assert reply["exit_code"] == (3 if fault == "usb" else 6), reply
    assert reply["task"]["called"] is after
    assert not reply["task"]["record_complete"] and not c.query("status")["tx"]["enabled"]


def test_abort_before_intent(bench, monkeypatch):
    srv, node, c, start = bench
    a = start()
    original = Recorder._write

    def conflict(rec):
        rec.path.mkdir(parents=True)
        original(rec)

    monkeypatch.setattr(Recorder, "_write", conflict)
    reply = run_tx(a)
    assert reply["exit_code"] == 5 and not node.calls
    assert c.query("tx.status", session=a.session, slot=1)["outcome"]["disposition"] == "NOT_CALLED"
    assert not c.query("status")["tx"]["enabled"]


def test_pinned_bytes_and_service_identity(bench, tmp_path):
    srv, node, c, start = bench
    file = tmp_path / "replace.json"
    file.write_bytes((EXAMPLES / "bench_echo.json").read_bytes())
    srv.action = load_action(file, ECHO.digest)
    file.write_bytes((EXAMPLES / "bench_mark.json").read_bytes())
    with pytest.raises(MonitorError) as err:
        load_action(file, ECHO.digest)
    assert err.value.code == 8
    a = start()
    assert run_tx(a)["result"] == "PASS"
    assert node.calls[0][1][:2] == b"\xa5\x01"
    old = srv.id
    new = Server(lambda: node, action=ECHO)
    invalid = new.dispatch(
        dict(version=1, request_id="old", service_id=old, method="connect", params=CONNECT)
    )
    assert invalid["code"] == 8 and new.session is None


def test_cancel_during_seal_and_after_done(bench, tmp_path):
    srv, node, c, start = bench
    a = start(3)
    with ThreadPoolExecutor(1) as pool:
        first = pool.submit(run_tx, a)
        key = dict(session=a.session, slot=1)
        until(lambda: bool(node.calls))
        until(lambda: c.query("tx.status", **key)["called"] is True)
        current = c.query("tx.status", **key)
        assert current["stage"] == "FINALIZING"
        reply = c.query("tx.cancel", **key, task=current["task_id"])
        assert reply["cancel_result"] == "ALREADY_COMMITTED" and reply["remaining"] == 0
        assert first.result(timeout=5)["result"] == "PASS"
    assert not c.query("status")["tx"]["enabled"]
    with pytest.raises(MonitorError):
        c.query("tx.prepare", session=a.session, slot=2, digest=ECHO.digest, output=str(tmp_path))
    assert len(node.calls) == 1


def test_cancel_historical_task(bench, tmp_path):
    srv, node, c, start = bench
    a = start(3)
    first = run_tx(a)
    assert first["result"] == "PASS"
    job = c.query("tx.prepare", session=a.session, slot=2, digest=ECHO.digest, output=str(tmp_path))
    old = c.query("tx.cancel", session=a.session, slot=1, task=first["task_id"])
    assert old["stage"] == "DONE" and old["cancel_result"] == "DRIVER_ACCEPTED"
    assert c.query("status")["tx"]["remaining"] == 1
    assert c.query("tx.status", session=a.session, slot=2)["task_id"] == job["task_id"]
    assert (
        c.query("tx.cancel", session=a.session, slot=2, task=job["task_id"])["cancel_result"]
        == "CANCELLED_BEFORE_CALL"
    )
    assert len(node.calls) == 1


def test_cancel_between_ready_and_commit(bench, monkeypatch):
    srv, node, c, start = bench
    a = start(3)

    def interleave(req, name):
        if req["method"] == "tx.commit":
            c.query("tx.cancel", session=a.session, slot=1, task=req["params"]["task"])
        return srv.dispatch(req)

    monkeypatch.setattr(ipc, "request", interleave)
    report = run_tx(a)
    assert (report["exit_code"], report["reason"]) == (8, "CANCELLED_BEFORE_CALL")
    assert report["task"]["stage"] == "DONE" and report["task"]["called"] is False
    assert not node.calls and verify_tx(a.output)["exit_code"] == 8


def test_query_during_record_creation(bench, monkeypatch, tmp_path):
    srv, node, c, start = bench
    a = start()
    key = dict(session=a.session, slot=1)
    original = Path.resolve
    entering, release = threading.Event(), threading.Event()

    def blocked(p, *args, **kwargs):
        if p == tmp_path / "record":
            entering.set()
            assert release.wait(4)
        return original(p, *args, **kwargs)

    monkeypatch.setattr(Path, "resolve", blocked)
    with ThreadPoolExecutor(1) as pool:
        pending = pool.submit(
            c.query, "tx.prepare", **key, digest=ECHO.digest, output=str(tmp_path)
        )
        try:
            assert entering.wait(3)
            current = c.query("tx.status", **key)
            assert current["stage"] == "PREPARING" and current["record_id"] is None
        finally:
            release.set()
        job = pending.result(4)
        assert job["task_id"] == current["task_id"] and job["record_id"]
        c.query("tx.cancel", **key, task=job["task_id"])
    assert not node.calls


def test_device_gone_before_record_allocation(bench, monkeypatch):
    srv, node, c, start = bench
    a = start(3)
    original = srv.session.start_record

    def close_before_create(*args, **kwargs):
        node.fail = True
        assert srv.session.done.wait(2)
        return original(*args, **kwargs)

    monkeypatch.setattr(srv.session, "start_record", close_before_create)
    reply = run_tx(a)
    assert reply["exit_code"] == 3
    status = c.query("tx.status", session=a.session, slot=1)
    assert (
        status["stage"] == "DONE" and status["record_id"] is None and not status["record_complete"]
    )
    assert status["called"] is False and status["reason"] == "DEVICE_ERROR"
    assert not node.calls


def test_record_timeout_keeps_writer_exclusive(bench, monkeypatch, tmp_path):
    srv, node, c, start = bench
    a = start(3)
    original = Recorder._write
    init = Recorder.__init__
    release = threading.Event()

    def before_ready(rec, *args, **kwargs):
        init(rec, *args, **kwargs)
        if rec.tx:
            monkeypatch.setattr(rec.ready, "wait", lambda timeout: False)

    def delayed(rec):
        if rec.tx:
            assert release.wait(4)
        original(rec)

    monkeypatch.setattr(Recorder, "__init__", before_ready)
    monkeypatch.setattr(Recorder, "_write", delayed)
    try:
        assert run_tx(a)["exit_code"] == 5
        assert srv.session.record_active()
        for method, params in (
            ("disconnect", {}),
            ("record.start", {"output": str(tmp_path / "late")}),
        ):
            with pytest.raises(MonitorError) as err:
                c.query(method, session=a.session, **params)
            assert err.value.code == 8
    finally:
        release.set()
        srv.session.grant.jobs[1].rec.thread.join(4)
    assert not srv.session.record_active() and not node.calls
    assert c.query("tx.status", session=a.session, slot=1)["stage"] == "DONE"
