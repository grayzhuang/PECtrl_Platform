"""接收计时独立时刻、证据损坏和隔离管理边界。"""

import json
import sqlite3
from contextlib import closing

import pytest
from pe_monitor import experiment
from pe_monitor.config import MonitorError
from pe_monitor.protocol import Frame
from pe_monitor.service import ipc
from test_batch import command, rx, save, EXAMPLES
from test_rx_diagnosis import MS, rule


def test_timing(tmp_path):
    from pe_monitor.storage.rx_trace import RxTrace
    from pe_monitor.rx_diagnosis import read_trace

    t = RxTrace()
    t.begin(200)

    def call(start, end, seq=None):
        b = () if seq is None else (Frame(seq, 0, 0, 320, b"", 0),)
        t.observe(200 + start * MS, 200 + end * MS, b)

    call(0, 1)
    call(3, 10, 10)
    call(15, 25)
    call(40, 60)
    call(110, 151, 11)
    call(151, 152, 12)
    call(155, 157)
    t.freeze(200 + 160 * MS)
    meta = dict(
        start_seq=10, end_seq=12, session_id="s", record_id="r", version="0.6.0", rx_trace=True
    )
    t.write(tmp_path, meta, "1" * 64)
    tr = read_trace(tmp_path, meta, "1" * 64)
    assert tr.info["rows"] == 3 and tr.info["empty_calls"] == 4
    assert tr.info["tail_empty_calls"] == 1 and tr.info["tail_empty_total_ns"] == 2 * MS
    gap = tr.match_returns(10, 11)
    assert gap["return_gap_ns"] == 141 * MS
    assert (gap["receive_ns"], gap["empty_total_ns"], gap["outside_ns"]) == (
        41 * MS,
        30 * MS,
        70 * MS,
    )
    assert (gap["empty_calls"], gap["empty_max_ns"]) == (2, 20 * MS)
    assert tr.match_returns(11, 12)["return_gap_ns"] == MS
    assert tr.match_returns(12, 13) is None
    assert (
        read_trace(tmp_path, dict(meta, session_id="other"), "1" * 64).info["status"] == "INVALID"
    )


@pytest.mark.parametrize("count", [0, 65535, 65536, 65537])
def test_trace_capacity(count, tmp_path):
    from pe_monitor.storage.rx_trace import RxTrace
    from pe_monitor.rx_diagnosis import read_trace

    t = RxTrace()
    t.begin(0)
    for i in range(count):
        t.observe(i * 10, i * 10 + 1, (Frame(i + 1, 0, 0, 320, b"", 0),))
    t.freeze(count * 10 + 10)
    m = dict(
        start_seq=1, end_seq=count, session_id="s", record_id="r", version="0.6.0", rx_trace=True
    )
    t.write(tmp_path, m, "a" * 64)
    tr = read_trace(tmp_path, m, "a" * 64)
    assert tr.info["status"] == ("TRUNCATED" if count > 65536 else "COMPLETE")
    assert tr.info["rows"] == min(count, 65536)
    assert tr.info["omitted"] == max(0, count - 65536)
    assert tr.info["first_omitted_seq"] == (65537 if count > 65536 else None)


def build(tmp_path, trace=True, rounds=1):
    plan = rx(rounds)
    plan["checks"] = [rule("seen", 320, 200)]
    if trace is not None:
        plan["rx_trace"] = trace
    return save(tmp_path, plan)


def connect(server, monkeypatch):
    sid = server.manage("connect", index=0, channel=0, mode="listen", bitrate=500000)["session_id"]
    calls = []

    def request(msg, name):
        if msg["method"] == "record.start":
            calls.append(msg["params"])
        return server.dispatch(msg)

    monkeypatch.setattr(ipc, "request", request)
    return sid, calls


def run(tmp_path, monkeypatch, capsys, sid, name="run", trace=True, rounds=1, code=0):
    return command(
        monkeypatch,
        capsys,
        "run",
        "--plan",
        build(tmp_path, trace, rounds),
        "--session",
        sid,
        "--output",
        tmp_path / name,
        "--condition",
        "synthetic",
        code=code,
    )


def test_preview(tmp_path, monkeypatch, capsys):
    def denied(*args, **kwargs):
        pytest.fail("预览不能访问服务")

    monkeypatch.setattr(ipc, "request", denied)
    result = command(monkeypatch, capsys, "preview", "--plan", build(tmp_path))
    assert result["rx_trace"] and "rx_trace_v1" in result["requires"] and result["max_calls"] == 0
    for value in (1, 0, "true", [], {}):
        command(monkeypatch, capsys, "preview", "--plan", build(tmp_path, value), code=2)
    for value in (False, None):
        assert "rx_trace" not in command(
            monkeypatch, capsys, "preview", "--plan", build(tmp_path, value)
        )
    plan = json.loads((EXAMPLES / "echo-demo.json").read_bytes())
    for value in (True, False):
        command(
            monkeypatch,
            capsys,
            "preview",
            "--plan",
            save(tmp_path, dict(plan, rx_trace=value)),
            code=2,
        )


def test_no_capability(server, monkeypatch, tmp_path, capsys):
    sid, calls = connect(server, monkeypatch)
    original = server.query

    def legacy(s, method, **params):
        val = original(s, method, **params)
        if method == "hello":
            val["capabilities"].pop("rx_trace_v1", None)
        return val

    monkeypatch.setattr(server, "query", legacy)
    result = run(tmp_path, monkeypatch, capsys, sid, code=8)
    assert not calls and result["reason"] == "RX_TRACE_UNAVAILABLE"
    assert run(tmp_path, monkeypatch, capsys, sid, "old", False)["passed"] == 1
    assert (
        "rx_trace" not in calls[0] and not (tmp_path / "old/round1/record/rx-trace.jsonl").exists()
    )


def test_managed_input(server, monkeypatch, tmp_path):
    sid, calls = connect(server, monkeypatch)
    with pytest.raises(MonitorError):
        server.manage("record.start", session=sid, output=str(tmp_path / "invalid"), rx_trace=1)
    assert not (tmp_path / "invalid").exists()
    with monkeypatch.context() as ctx:
        ctx.setattr(server.session, "grant", object())
        with pytest.raises(MonitorError) as err:
            server.manage(
                "record.start", session=sid, output=str(tmp_path / "denied"), rx_trace=True
            )
        assert err.value.code == 8 and not (tmp_path / "denied").exists()


def test_batch_trace(server, tmp_path, capsys, monkeypatch):
    sid, calls = connect(server, monkeypatch)
    s = run(tmp_path, monkeypatch, capsys, sid, rounds=2)
    assert len(calls) == 2 and all(c["rx_trace"] is True for c in calls)
    for i, row in enumerate(s["rounds"], 1):
        assert row["rx_diagnosis"]["trace_status"] == "COMPLETE"
        record = tmp_path / f"run/round{i}/record"
        entries = [json.loads(x) for x in (record / "rx-trace.jsonl").read_bytes().splitlines()]
        with closing(sqlite3.connect(record / "capture.sqlite")) as db:
            seqs = [f[0] for f in db.execute("select seq from frames order by seq")]
        assert entries[0]["record_id"] == row["record_id"]
        assert [v["first_seq"] for v in entries[1:-1]] == seqs
        assert all(x["count"] == 1 for x in entries[1:-1])

    def verify(name, code=0):
        return command(
            monkeypatch,
            capsys,
            "verify",
            "--dir",
            tmp_path / "run",
            "--output",
            tmp_path / name,
            code=code,
        )

    assert verify("good")["differences"] == []
    gaps = tmp_path / "run/round1/rx-gaps.jsonl"
    gaps.write_bytes(b"changed")
    assert "round1.rx_diagnosis" in verify("changed")["differences"]
    gaps.write_bytes(b"")
    one = tmp_path / "run/round1/record/rx-trace.jsonl"
    two = tmp_path / "run/round2/record/rx-trace.jsonl"
    original = one.read_bytes()
    for i, changed in enumerate(
        [two.read_bytes(), original.splitlines()[0] + b"\n", original + b" ", b"{}"]
    ):
        one.write_bytes(changed)
        assert verify("invalid" + str(i), 6)["rounds"][0]["exit_code"] == 6
    one.unlink()
    assert verify("missing", 6)["exit_code"] == 6


def test_write_error(server, tmp_path, monkeypatch, capsys):
    from pe_monitor.storage.rx_trace import RxTrace

    def fail(*args):
        raise OSError("附加记录写入失败")

    monkeypatch.setattr(RxTrace, "write", fail)
    sid, calls = connect(server, monkeypatch)
    s = run(tmp_path, monkeypatch, capsys, sid, rounds=2, code=5)
    assert len(calls) == 1 and s["rounds"][1]["result"] == "NOT_RUN"
    v = json.loads((tmp_path / "run/round1/evaluation.json").read_bytes())
    assert v["record_complete"] and v["trace"]["status"] == "WRITE_ERROR"
    command(
        monkeypatch,
        capsys,
        "verify",
        "--dir",
        tmp_path / "run",
        "--output",
        tmp_path / "missing",
        code=6,
    )


def test_three_delay_sources(tmp_path):
    """相同主机间隔分解为非空调用、两次空调用、函数外三种延迟。"""
    from pe_monitor.storage.rx_trace import RxTrace
    from test_batch import recording
    from test_rx_diagnosis import period

    times = [0, 60, 60, 120, 180]
    ticks = [t for i in range(5) for t in (i * 100, i * 100 + 1)]
    p = recording(
        tmp_path / "capture.sqlite", ticks=ticks, ns=[t * MS for t in times for _ in range(2)]
    )
    with closing(sqlite3.connect(p)) as db:
        meta = json.loads(db.execute("select metadata from session").fetchone()[0])
        meta.update(
            version="0.6.0",
            rx_trace=True,
            session_id="s",
            tick_ns=100000,
            end_ns=200 * MS,
            deadline_ns=200 * MS,
            duration=0.2,
        )
        db.execute("update frames set can_id=225 where seq%2=0")
        db.execute("update session set metadata=?", (json.dumps(meta),))
        db.commit()
    plan = experiment.load_plan(
        save(
            tmp_path,
            dict(
                rx(),
                duration_ms=200,
                rx_trace=True,
                checks=[rule(), period(), rule("other", 225), period("second", 225)],
            ),
        )
    )
    t = RxTrace()
    t.begin(0)
    for start, stop, seq in [
        (0, 0, 1),
        (0, 60, 3),
        (60, 60, 5),
        (60, 80, None),
        (80, 120, None),
        (120, 120, 7),
        (180, 180, 9),
    ]:
        pair = (
            ()
            if seq is None
            else tuple(Frame(i, stop * MS, 0, 224, b"", 0) for i in [seq, seq + 1])
        )
        t.observe(start * MS, stop * MS, pair)
    t.freeze(200 * MS)
    t.write(tmp_path, meta, experiment.digest(p))
    out = tmp_path / "out"
    out.mkdir()
    result = experiment.evaluate(plan, p, out)
    assert result["exit_code"] == 9 and result["trace"]["status"] == "COMPLETE"
    assert result["checks"]["period"]["exit_code"] == result["checks"]["second"]["exit_code"] == 0
    gaps = [json.loads(x) for x in (out / "rx-gaps.jsonl").read_bytes().splitlines()]
    assert [(x["left_last_seq"], x["right_first_seq"]) for x in gaps] == [(2, 3), (6, 7), (8, 9)]
    assert [x["right_same_host_frames"] for x in gaps] == [4, 2, 2]
    assert [x["device_ns"] for g in gaps for x in g["hits"]] == [10 * MS] * 6
    parts = [g["receive_timing"] for g in gaps]
    assert [p["return_gap_ns"] for p in parts] == [60 * MS] * 3
    assert [p["receive_ns"] for p in parts] == [60 * MS, 0, 0]
    assert [p["empty_total_ns"] for p in parts] == [0, 60 * MS, 0]
    assert [p["empty_calls"] for p in parts] == [0, 2, 0]
    assert [p["outside_ns"] for p in parts] == [0, 0, 60 * MS]


def test_disabled(server, tmp_path, capsys, monkeypatch):
    from pe_monitor.core import session
    from pe_monitor.storage import recorder, rx_trace
    import time

    def forbidden(*args):
        raise AssertionError("未要求计时")

    class Clock:
        perf_counter_ns = staticmethod(forbidden)

        def __getattr__(self, name):
            return getattr(time, name)

    for module in (session, recorder):
        monkeypatch.setattr(module, "time", Clock())
    monkeypatch.setattr(rx_trace, "RxTrace", forbidden)
    sid, calls = connect(server, monkeypatch)
    s = run(tmp_path, monkeypatch, capsys, sid, trace=None)
    assert s["passed"] == 1 and len(calls) == 1 and "rx_trace" not in calls[0]


def test_trace_compare(server, tmp_path, capsys, monkeypatch):
    sid, calls = connect(server, monkeypatch)
    for name in ("a", "b", "off"):
        run(tmp_path, monkeypatch, capsys, sid, name, name != "off")

    def compare(name, output, code=0):
        return command(
            monkeypatch,
            capsys,
            "compare",
            "--base",
            tmp_path / "a",
            "--candidate",
            tmp_path / name,
            "--output",
            tmp_path / output,
            code=code,
        )

    assert compare("b", "equal")["comparable"]
    report = json.loads((tmp_path / "equal/comparison.json").read_bytes())
    metrics = {x["metric"]: x for x in report["pairs"][0]["metrics"]}
    assert metrics["host_gap_intervals"]["delta"] == 0
    assert metrics["longest_gap_ns"]["delta"] is None
    assert "rx_trace" in {x["field"] for x in compare("off", "different", 10)["blockers"]}
    path = tmp_path / "b/round1/record/rx-trace.jsonl"
    # JSON 内容仍合法，改动前台登记的字节摘要也必须被拒绝。
    path.write_bytes(path.read_bytes().replace(b"{", b"{ ", 1))
    assert not compare("b", "edited", 6)["comparable"]
    assert len(calls) == 3


def test_conflicts(server, tmp_path, capsys, monkeypatch):
    from conftest import until

    sid, calls = connect(server, monkeypatch)
    server.manage("record.start", session=sid, output=str(tmp_path / "busy"))
    until(lambda: server.session.rec.state == "Recording")
    run(tmp_path, monkeypatch, capsys, sid, "conflict", code=8)
    run(tmp_path, monkeypatch, capsys, "other", "wrong", code=8)
    assert not calls and server.session.rec.state == "Recording"


def test_overflow_preserves_capture(server, tmp_path, capsys, monkeypatch):
    from pe_monitor.storage import rx_trace

    monkeypatch.setattr(rx_trace, "CAPACITY", 1)
    sid, calls = connect(server, monkeypatch)
    s = run(tmp_path, monkeypatch, capsys, sid, rounds=2, code=10)
    assert len(calls) == 1 and s["rounds"][1]["result"] == "NOT_RUN"
    v = json.loads((tmp_path / "run/round1/evaluation.json").read_bytes())
    assert v["record_complete"] and v["trace"]["status"] == "TRUNCATED"
    assert v["trace"]["omitted"] == s["rounds"][0]["frames_saved"] - 1 > 0
    result = command(
        monkeypatch,
        capsys,
        "verify",
        "--dir",
        tmp_path / "run",
        "--output",
        tmp_path / "check",
        code=10,
    )
    assert not result["differences"]


def test_receive_error(server, tmp_path, capsys, monkeypatch):
    sid, calls = connect(server, monkeypatch)
    source = server.session.source
    receive = source.receive

    def fail(first):
        if server.session.rec and server.session.rec.state == "Recording":
            raise OSError("测试源接收中断")
        return receive(first)

    monkeypatch.setattr(source, "receive", fail)
    s = run(tmp_path, monkeypatch, capsys, sid, rounds=2, code=3)
    assert len(calls) == 1 and s["rounds"][1]["result"] == "NOT_RUN"
    assert not (tmp_path / "run/round1/record/rx-trace.jsonl").exists()


def test_cannot_create(server, tmp_path, capsys, monkeypatch):
    from pe_monitor.storage import rx_trace

    sid, calls = connect(server, monkeypatch)

    def fail():
        raise MemoryError

    with monkeypatch.context() as ctx:
        ctx.setattr(rx_trace, "RxTrace", fail)
        run(tmp_path, monkeypatch, capsys, sid, code=5)
    assert not (tmp_path / "run/round1/record").exists()
    with pytest.raises(MonitorError) as error:
        server.manage("record.start", session=sid, output=str(tmp_path), rx_trace=True)
    assert error.value.code == 5 and not (tmp_path / "rx-trace.jsonl").exists()
    assert server.session.rec is None


def test_multi_frame_lookahead(tmp_path):
    """同一调用内的一对帧没有跨调用计时，仍能匹配随后的真实调用边界。"""
    from pe_monitor.storage.rx_trace import RxTrace
    from pe_monitor.rx_diagnosis import read_trace

    t = RxTrace()
    t.begin(0)
    frames = tuple(Frame(i, 0, 0, 320, b"", 0) for i in range(1, 5))
    t.observe(0, 10, frames[:2])
    t.observe(15, 20, frames[2:])
    t.freeze(22)
    m = dict(start_seq=1, end_seq=4, session_id="s", record_id="r", version="0.6.0", rx_trace=True)
    t.write(tmp_path, m, "1" * 64)
    tr = read_trace(tmp_path, m, "1" * 64)
    assert tr.match_returns(1, 2) is None
    assert tr.match_returns(2, 3)["return_gap_ns"] == 10
    assert tr.match_returns(3, 4) is None


@pytest.mark.parametrize(
    "idx,edit",
    [
        (0, dict(capacity=65536.0)),
        (1, dict(count=0)),
        (2, dict(first_seq=1)),
        (2, dict(enter_ns=0)),
        (2, dict(return_ns=2)),
        (2, dict(empty_calls=1, empty_total_ns=5, empty_max_ns=5)),
        (2, dict(empty_calls=2, empty_total_ns=2, empty_max_ns=0)),
        (-1, dict(rows=3)),
        (-1, dict(elapsed_ns=3)),
        (-1, dict(omitted=1, first_omitted_seq=3)),
    ],
)
def test_invalid_trace_fields(tmp_path, idx, edit):
    from pe_monitor.storage.rx_trace import RxTrace
    from pe_monitor.rx_diagnosis import read_trace

    t = RxTrace()
    t.begin(0)
    t.observe(0, 1, (Frame(1, 0, 0, 320, b"", 0),))
    t.observe(4, 5, (Frame(2, 0, 0, 320, b"", 0),))
    t.freeze(8)
    m = dict(start_seq=1, end_seq=2, session_id="s", record_id="r", version="0.6.0", rx_trace=True)
    t.write(tmp_path, m, "1" * 64)
    path = tmp_path / "rx-trace.jsonl"
    lines = [json.loads(x) for x in path.read_bytes().splitlines()]
    lines[idx].update(edit)
    path.write_bytes(b"".join(json.dumps(x).encode() + b"\n" for x in lines))
    trace = read_trace(tmp_path, m, "1" * 64)
    assert trace.info["status"] == "INVALID" and trace.match_returns(1, 2) is None


def test_change_before_next_round(server, monkeypatch, tmp_path, capsys):
    sid, calls = connect(server, monkeypatch)
    original = server.query

    def query(s, method, **params):
        reply = original(s, method, **params)
        if calls and method == "hello":
            reply["capabilities"]["rx_trace_v1"] = False
        return reply

    monkeypatch.setattr(server, "query", query)
    result = run(tmp_path, monkeypatch, capsys, sid, rounds=3, code=8)
    assert result["reason"] == "RX_TRACE_UNAVAILABLE"
    assert result["started"] == len(calls) == result["passed"] == 1
    assert result["rounds"][1]["result"] == result["rounds"][2]["result"] == "NOT_RUN"


def test_unlimited_trace(server, tmp_path, capsys, monkeypatch):
    sid, calls = connect(server, monkeypatch)
    plan = dict(
        rx(), rx_trace=True, checks=[dict(name="seen", kind="presence", id=320, frame="std-data")]
    )
    result = command(
        monkeypatch,
        capsys,
        "run",
        "--plan",
        save(tmp_path, plan),
        "--session",
        sid,
        "--output",
        tmp_path / "run",
        "--condition",
        "synthetic",
    )
    diag = result["rounds"][0]["rx_diagnosis"]
    assert (
        len(calls) == 1 and diag["status"] == "NOT_REQUESTED" and diag["trace_status"] == "COMPLETE"
    )
    assert not (tmp_path / "run/round1/rx-gaps.jsonl").exists()
    # 派生报告坏掉仍须复核原件，不能从报告读取任意路径。
    report = tmp_path / "run/round1/evaluation.json"
    data = json.loads(report.read_bytes())
    data["trace"] = "broken"
    report.write_text(json.dumps(data))
    result = command(
        monkeypatch, capsys, "verify", "--dir", tmp_path / "run", "--output", tmp_path / "recheck"
    )
    assert "round1.trace" in result["differences"] and "round1.evaluation" in result["differences"]


def test_in_progress_trace(server, tmp_path, monkeypatch):
    import threading
    from pe_monitor.storage.rx_trace import RxTrace
    from conftest import until

    sid, calls = connect(server, monkeypatch)
    held = threading.Event()
    release = threading.Event()
    write = RxTrace.write

    def pending(t, directory, meta, source):
        held.set()
        release.wait(6)
        return write(t, directory, meta, source)

    monkeypatch.setattr(RxTrace, "write", pending)
    dest = tmp_path / "first"
    server.manage("record.start", session=sid, output=str(dest), rx_trace=True)
    rec = server.session.rec
    until(lambda: rec.state == "Recording")
    server.manage("record.stop", session=sid, record_id=rec.id)
    try:
        assert held.wait(3)
        assert rec.state == "Finalizing" and not (dest / "rx-trace.jsonl").exists()
        with closing(
            sqlite3.connect((dest / "capture.sqlite").as_uri() + "?mode=ro", uri=True)
        ) as db:
            meta = json.loads(db.execute("select metadata from session").fetchone()[0])
            assert meta["complete"]
        with pytest.raises(MonitorError) as err:
            server.manage(
                "record.start", session=sid, output=str(tmp_path / "second"), rx_trace=True
            )
        assert err.value.code == 8 and not (tmp_path / "second").exists()
    finally:
        release.set()
        rec.thread.join(5)
    assert rec.state == "Complete" and rec.status()["trace"]["status"] == "COMPLETE"
