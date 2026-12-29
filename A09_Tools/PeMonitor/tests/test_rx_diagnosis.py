"""手写窗口、序号和时标。判据不从正式检查器派生。"""

import json
import sqlite3
from contextlib import closing

import pytest
from pe_monitor.experiment import load_plan, evaluate
from test_batch import recording, rx, save

MS = 1000000


def rule(name="seen", ident=224, limit=50):
    return dict(name=name, kind="presence", id=ident, frame="std-data", max_silence_ms=limit)


def period(name="period", ident=224):
    return dict(
        name=name, kind="period", id=ident, frame="std-data", expected_ms=10, tolerance_ms=0.2
    )


def sample(root, ns, checks=None, *, ticks=None, ids=None, end=150, skip=(), invalid=()):
    root.mkdir(exist_ok=True)
    p = recording(
        root / "a.db", ticks=list(range(len(ns))) if ticks is None else ticks, ns=ns, skip=skip
    )
    with closing(sqlite3.connect(p)) as db:
        meta = json.loads(db.execute("select metadata from session").fetchone()[0])
        meta.update(tick_ns=1, end_ns=end * MS, deadline_ns=end * MS, duration=end / 1000)
        db.execute("update session set metadata=?", (json.dumps(meta),))
        if ids:
            db.executemany(
                "update frames set can_id=? where seq=?", ((i, n) for n, i in enumerate(ids, 1))
            )
        for n in invalid:
            db.execute("update frames set valid=0 where seq=?", (n,))
        db.commit()
    plan = load_plan(save(root, dict(rx(), duration_ms=end, checks=checks or [rule()])))
    dest = root / "round1"
    dest.mkdir()
    res = evaluate(plan, p, dest)
    path = dest / "rx-gaps.jsonl"
    events = (
        [json.loads(line) for line in path.read_bytes().splitlines()] if path.is_file() else None
    )
    return res, res["rx_diagnosis"], events


@pytest.mark.parametrize(
    "ns,edge",
    [
        ([50 * MS, 100 * MS], None),
        ([50 * MS, 100 * MS + 1], "BETWEEN"),
        ([50 * MS + 1, 100 * MS], "LEADING"),
        ([50 * MS, 100 * MS - 1], "TRAILING"),
    ],
)
def test_edges(tmp_path, ns, edge):
    r, d, e = sample(tmp_path, ns)
    assert r["exit_code"] == (9 if edge else 0)
    assert d["status"] == "COMPLETE" and d["violations"] == d["intervals"] == len(e) == int(
        bool(edge)
    )
    if edge:
        assert e[0]["edge"] == edge and e[0]["gap_ns"] == 50000001
        hit = e[0]["hits"][0]
        assert (hit["previous_seq"] is None) == (edge == "LEADING")
        assert (hit["seq"] is None) == (edge == "TRAILING")
    else:
        assert d["longest"] is d["first"] is None


@pytest.mark.parametrize("interior", [False, True])
@pytest.mark.parametrize("reverse", [False, True])
def test_trailing_at_same_endpoint(tmp_path, interior, reverse):
    # 录制终点的 225 只结束自己的间隔，不能计作尾段开区间内的其他报文。
    ids = [224, 225, 224, 225] + ([226] if interior else []) + [225]
    ns = [0, 0, 50 * MS, 50 * MS] + ([100 * MS] if interior else []) + [150 * MS]
    checks = [rule("tail", 224), rule("pair", 225)]
    if reverse:
        checks.reverse()
    result, diagnosis, events = sample(tmp_path, ns, checks, ids=ids)
    assert result["exit_code"] == 9 and diagnosis["intervals"] == 2
    assert {event["traffic"] for event in events} == {
        "OTHER_TRAFFIC" if interior else "NO_INTERVENING_FRAME"
    }
    assert [event["hits"][0]["rule"] for event in events] == [c["name"] for c in checks]
    assert [event["edge"] for event in events] == (
        ["BETWEEN", "TRAILING"] if reverse else ["TRAILING", "BETWEEN"]
    )
    assert diagnosis["first"]["line"] == diagnosis["longest"]["line"] == 1


@pytest.mark.parametrize("lost", [None, 0, 2])
def test_recorded_queue_loss(tmp_path, lost):
    src = recording(tmp_path / "capture.sqlite")
    with closing(sqlite3.connect(src)) as db:
        meta = json.loads(db.execute("select metadata from session").fetchone()[0])
        if lost is not None:
            meta["queue"] = {"lost": lost}
        if lost:
            meta.update(complete=False, state="Incomplete", end_seq=5)
        db.execute("update session set metadata=?", (json.dumps(meta),))
        db.commit()
    plan = load_plan(save(tmp_path, rx()))
    result = evaluate(plan, src, tmp_path)
    assert result["record_queue_lost"] == lost
    assert result["process_queue_lost"] is None
    assert result["exit_code"] == (6 if lost else 0)


def test_online_record_queue_loss(server, tmp_path, monkeypatch, capsys):
    from pe_monitor.storage.recorder import Recorder
    from test_batch import run_rx

    begin = Recorder.begin

    def full(recorder, seq, ns):
        recorder.queue.capacity = 0
        return begin(recorder, seq, ns)

    monkeypatch.setattr(Recorder, "begin", full)
    out = tmp_path / "overflow"
    summary = run_rx(server, monkeypatch, capsys, tmp_path, out, code=6)
    assert summary["started"] == 1
    assert [r["result"] for r in summary["rounds"][1:]] == ["NOT_RUN", "NOT_RUN"]
    result = json.loads((out / "round1/evaluation.json").read_bytes())
    assert result["exit_code"] == 6 and result["record_queue_lost"] == 1
    assert result["process_queue_lost"] is None


def test_absent_and_no_limit(tmp_path):
    r, d, e = sample(tmp_path / "empty", [])
    assert r["reason"] == "TARGET_ABSENT" and d["absent"] == ["seen"] and e == []
    r, d, e = sample(tmp_path / "length", [10 * MS], rx()["checks"])
    assert d["status"] == "NOT_REQUESTED" and d["intervals"] is None and e is None


@pytest.mark.parametrize("extra,split", [(False, 0), (True, 0), (True, 1)])
def test_merge_and_traffic(tmp_path, extra, split):
    ids = [225, 224] + ([226] if extra else []) + [225, 224, 226]
    ns = (
        [10 * MS] * 2
        + ([60 * MS] if extra else [])
        + [135 * MS, 135 * MS + split, 135 * MS + split]
    )
    checks = [rule(), rule("other", 225), rule("early", 224, 30)]
    r, d, e = sample(tmp_path, ns, checks, ids=ids)
    assert d["violations"] == 3 and d["intervals"] == len(e) == 1 + split
    assert d["first"]["rule"] == "early" and d["first"]["deadline_ns"] == 40 * MS
    assert e[0]["traffic"] == ("OTHER_TRAFFIC" if extra else "NO_INTERVENING_FRAME")
    assert e[-1]["right_same_host_frames"] == 3 - split
    assert d["first"]["line"] == len(e)
    assert all(not hit["periods"] for x in e for hit in x["hits"])


@pytest.mark.parametrize(
    "dt,expected",
    [
        (10 * MS, True),
        (9800000, True),
        (10200000, True),
        (9799999, False),
        (10200001, False),
        (20 * MS, False),
    ],
)
def test_two_clocks(tmp_path, dt, expected):
    for rev in (False, True):
        checks = [rule(), period(), dict(period("strict"), tolerance_ms=0)]
        r, d, e = sample(
            tmp_path / str(rev),
            [0, 10 * MS, 135 * MS],
            checks[::-1] if rev else checks,
            ticks=[0, 10 * MS, 10 * MS + dt],
        )
        h = e[0]["hits"][0]
        assert h["device_ns"] == dt
        states = {p["rule"]: p["state"] for p in h["periods"]}
        assert states["period"] == ("IN_RANGE" if expected else "OUT_OF_RANGE")
        assert states["strict"] == ("IN_RANGE" if dt == 10 * MS else "OUT_OF_RANGE")
        assert (r["checks"]["period"]["exit_code"] == 0) == expected
        assert r["checks"]["seen"]["exit_code"] == 9
    r, d, e = sample(
        tmp_path / "device",
        [0, 10 * MS, 20 * MS],
        [rule(), period()],
        ticks=[0, 10 * MS, 30 * MS],
        end=30,
    )
    assert r["reason"] == "PERIOD_OUT_OF_RANGE" and not e


@pytest.mark.parametrize("rollback", [False, True])
def test_segment_other_key(tmp_path, rollback):
    ticks = [20, 0, 30] if rollback else [20, 21, 30]
    r, d, e = sample(
        tmp_path,
        [0, MS, 125 * MS],
        [rule(), period()],
        ids=[224, 226, 224],
        ticks=ticks,
        invalid=() if rollback else (2,),
    )
    h = e[0]["hits"][0]
    assert h["device_ns"] is None and h["periods"][0]["state"] == "UNKNOWN"
    assert r["checks"]["period"]["exit_code"] == 10 and r["exit_code"] == 9


def test_invalid_evidence(tmp_path):
    r, d, e = sample(tmp_path / "missing", [0, MS, 100 * MS], skip=[1])
    assert r["exit_code"] == 6 and d["status"] == "UNAVAILABLE" and e is None
    r, d, e = sample(tmp_path / "time", [0, 90 * MS, 100 * MS, 80 * MS])
    assert d["status"] == "UNAVAILABLE" and d["invalid_seq"] == 4 and e is None
    assert not list((tmp_path / "time/round1").glob("rx-gaps*"))


def test_first_longest(tmp_path):
    r, d, e = sample(tmp_path, [0, 125 * MS, 266 * MS, 407 * MS], end=410)
    assert d["first"]["line"] == 1 and d["longest"]["line"] == 2 and d["intervals"] == 3
    assert r["context"]["complete"] and r["context"]["frames"] == 0
    assert [ev["gap_ns"] for ev in e] == [125 * MS, 141 * MS, 141 * MS]


def test_scan_isolated(tmp_path, monkeypatch):
    from pe_monitor.experiment import evaluate_rx, digest
    from pe_monitor.storage.reader import Capture

    path = recording(tmp_path / "source", ns=[0, 58 * MS, 95 * MS])
    plan = load_plan(save(tmp_path, dict(rx(), checks=[rule(), period()])))
    source = Capture.timed
    calls = []

    def once(db, **options):
        assert not calls
        calls.append(options)
        return source(db, **options)

    monkeypatch.setattr(Capture, "timed", once)
    with Capture.open(path, view="raw") as db:
        result = evaluate_rx(db, plan, tmp_path, digest(path))
    assert calls == [{"from_seq": 1}]
    assert result["rx_diagnosis"]["violations"] == 1
    assert result["checks"]["period"]["counts"]["intervals"] == 2


@pytest.mark.parametrize(
    "damage", ["missing_tick", "malformed", "unknown_host", "missing_both", "missing_count"]
)
def test_unavailable_evidence(tmp_path, damage):
    p = recording(tmp_path / "source", ns=[0, 10 * MS, 94 * MS])
    with closing(sqlite3.connect(p)) as db:
        if damage == "missing_tick":
            meta = json.loads(db.execute("select metadata from session").fetchone()[0])
            meta["tick_ns"] = None
            db.execute("update session set metadata=?", (json.dumps(meta),))
        elif damage == "malformed":
            db.execute("update frames set dlc=9 where seq=2")
        elif damage == "missing_count":
            db.execute("update frames set timestamp=NULL where seq=2")
        else:
            db.execute("update frames set ns=NULL where seq=2")
            if damage == "missing_both":
                db.execute("update frames set valid=0")
        db.commit()
    plan = load_plan(save(tmp_path, dict(rx(), checks=[rule(), period()])))
    out = tmp_path / "round1"
    out.mkdir()
    result = evaluate(plan, p, out)
    d = result["rx_diagnosis"]
    if damage in ("missing_tick", "missing_count"):
        assert result["exit_code"] == 9 and result["checks"]["period"]["exit_code"] == 10
        hit = json.loads((out / "rx-gaps.jsonl").read_bytes())["hits"][0]
        assert hit["device_ns"] is None and hit["periods"][0]["state"] == "UNKNOWN"
    else:
        assert result["exit_code"] == 10
        assert d["status"] == "UNAVAILABLE" and d["invalid_seq"] == 2
        assert not (out / "rx-gaps.jsonl").exists()
        if damage == "unknown_host":
            assert result["checks"]["period"]["exit_code"] == 0
