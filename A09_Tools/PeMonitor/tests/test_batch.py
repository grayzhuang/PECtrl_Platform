"""实验批次，使用手写计划、原始帧及独立管道，禁止访问默认服务。"""

import json
import sys
from pathlib import Path

import pytest
from pe_monitor import cli
from pe_monitor.service import ipc

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


@pytest.fixture(autouse=True)
def isolated(monkeypatch):
    def denied(*args, **kwargs):
        pytest.fail("不允许访问默认服务")

    monkeypatch.setattr(ipc, "request", denied)


def command(monkeypatch, capsys, *args, code=0):
    monkeypatch.setattr(sys, "argv", ["pe-monitor", "experiment", *map(str, args), "--json"])
    status = cli.main()
    out = capsys.readouterr().out
    assert len(out.splitlines()) == 1
    result = json.loads(out)
    assert status == code == result["exit_code"], result
    return result


def rx(rounds=1):
    return dict(
        schema=1,
        kind="rx",
        source="synthetic",
        rounds=rounds,
        bus=dict(mode="listen", channel=0, index=0, bitrate="500k"),
        duration_ms=100,
        checks=[
            dict(name="exists", kind="presence", id=224, frame="std-data"),
            dict(name="len", kind="length", id=224, frame="std-data", dlc=7),
        ],
        context=dict(before_ms=20, after_ms=20),
    )


def save(dir, plan):
    p = dir / "plan.json"
    p.write_text(json.dumps(plan), encoding="utf-8")
    return p


@pytest.mark.parametrize("n", [1, 3, 16])
def test_preview(tmp_path, monkeypatch, capsys, n):
    path = save(tmp_path, rx(n))
    v = command(monkeypatch, capsys, "preview", "--plan", path)
    assert v["bus"]["bitrate"] == 500000 and v["total_ns"] == n * 100000000
    assert v["max_calls"] == 0 and v["checks"]["len"]["rule"] == {"dlc": 7}
    assert list(tmp_path.iterdir()) == [path]


@pytest.mark.parametrize(
    "diff",
    [
        dict(rounds=False),
        dict(rounds=0),
        dict(rounds=17),
        dict(duration_ms=True),
        dict(kind="fixed"),
        dict(checks=[]),
        dict(checks=rx()["checks"] * 2),
        dict(spec="x"),
        dict(source="live"),
        dict(checks=[dict(rx()["checks"][0], frame="std")]),
        dict(context={"before_ms": 1}),
        dict(duration_ms=0),
        dict(schema=1.0),
    ],
)
def test_reject(tmp_path, monkeypatch, capsys, diff):
    p = save(tmp_path, dict(rx(), **diff))
    command(
        monkeypatch,
        capsys,
        "run",
        "--plan",
        p,
        "--session",
        "s",
        "--output",
        tmp_path / "o",
        code=2,
    )
    assert not (tmp_path / "o").exists()


def test_bad_json_and_args(tmp_path, monkeypatch, capsys):
    p = save(tmp_path, rx())
    p.write_text('{"schema":1,' + p.read_text()[1:])
    command(monkeypatch, capsys, "preview", "--plan", p, code=2)
    command(monkeypatch, capsys, "preview", "--plan", p, "--bogus", code=2)
    command(monkeypatch, capsys, "bad", code=2)
    command(
        monkeypatch,
        capsys,
        "verify",
        "--plan",
        p,
        "--dir",
        tmp_path,
        "--output",
        tmp_path / "x",
        code=2,
    )


def recording(p, ticks=(1, 101, 201), *, record="r", **kwargs):
    import sqlite3

    from test_checks import fixture_db

    fixture_db(p, ticks, **kwargs).close()
    db = sqlite3.connect(p)
    m = json.loads(db.execute("select metadata from session").fetchone()[0])
    m.update(
        source="synthetic", index=0, mode="listen", duration=0.1, record_id=record, version="0.4.0"
    )
    db.execute("update session set metadata=?", (json.dumps(m),))
    db.commit()
    db.close()
    return p


def test_single_scan(tmp_path):
    from pe_monitor.checks import check_many, make_rule
    from pe_monitor.storage.reader import Capture

    specs = {
        "period": make_rule("period", 224, "std-data", expected_ms=10, tolerance_ms=0),
        "length": make_rule("length", 224, "std-data", dlc=7),
    }
    with Capture.open(
        recording(tmp_path / "db", data=[bytes(7), bytes(8), bytes(7)]), view="raw"
    ) as src:
        rows = src.timed(from_seq=1)
        out = check_many(specs, rows, src.provenance(), {})
        assert out["period"]["timebase"] == "device"
        assert out["period"]["counts"]["intervals"] == 2
        assert out["length"]["first_violation"]["seq"] == 2
        assert out["length"]["counts"] == dict(scanned=3, matched=3, violations=1)


def test_cover():
    from pe_monitor.capture import capture_coverage

    meta = dict(start_ns=40, deadline_ns=100000040, end_ns=100000040, duration=0.1)
    assert capture_coverage(meta, 0.1)
    for item in (dict(end_ns=100000039), dict(deadline_ns=100000041), dict(duration=None)):
        assert not capture_coverage(dict(meta, **item), 0.1)


def test_locate(tmp_path, capsys, monkeypatch):
    src = recording(tmp_path / "f", ns=[0, 3_000_000, 8_000_000], data=[bytes(1), b"\x10", b"\x10"])
    out = tmp_path / "event"
    v = command(
        monkeypatch,
        capsys,
        "locate",
        "--file",
        src,
        "--id",
        224,
        "--frame",
        "std-data",
        "--byte",
        0,
        "--mask",
        "0x10",
        "--value",
        16,
        "--before-ms",
        10,
        "--after-ms",
        5,
        "--output",
        out,
        code=10,
    )
    assert v["anchor"]["seq"] == 2 and v["missing_before_ns"] == 7000000
    assert [json.loads(row)["seq"] for row in (out / "frames.jsonl").read_text().splitlines()] == [
        1,
        2,
        3,
    ]
    for x, seq, code in (("found", 2, 0), ("none", 4, 4)):
        command(
            monkeypatch,
            capsys,
            "locate",
            "--file",
            src,
            "--seq",
            seq,
            "--before-ms",
            0,
            "--after-ms",
            0,
            "--output",
            tmp_path / x,
            code=code,
        )


def test_import_groups(tmp_path, monkeypatch, capsys):
    files = []
    for i in range(3):
        p = recording(
            tmp_path / f"{i}.db",
            record=str(i),
            data=[bytes(7), bytes(8 if i == 1 else 7), bytes(7)],
        )
        files.extend(["--input", p])
    plan = save(tmp_path, rx(3))
    out = tmp_path / "review"
    s = command(monkeypatch, capsys, "verify", "--plan", plan, *files, "--output", out, code=9)
    assert [item["exit_code"] for item in s["rounds"]] == [0, 9, 0]
    assert s["execution"] is None and s["passed"] == 2
    assert json.loads((out / "round2/event.json").read_bytes())["anchor"]["seq"] == 2
    command(
        monkeypatch,
        capsys,
        "verify",
        "--plan",
        plan,
        *files[:2] * 3,
        "--output",
        tmp_path / "copy",
        code=6,
    )


def test_bad_slots_and_digest(tmp_path, monkeypatch, capsys):
    import shutil

    spec = shutil.copy(EXAMPLES / "bench_echo.json", tmp_path)
    p = save(
        tmp_path, dict(schema=1, kind="echo", source="synthetic", rounds=3, spec=Path(spec).name)
    )
    v = command(monkeypatch, capsys, "preview", "--plan", p)
    assert v["max_calls"] == 3
    for slots, digest, code in [("1-2", v["action"]["digest"], 2), ("1-3", "0" * 64, 8)]:
        command(
            monkeypatch,
            capsys,
            "run",
            "--plan",
            p,
            "--session",
            "s",
            "--slots",
            slots,
            "--digest",
            digest,
            "--output",
            tmp_path / "o",
            code=code,
        )


def live_plan(tmp_path, n=3):
    plan = rx(n)
    for step in plan["checks"]:
        step["id"] = 320
    plan["checks"][1]["dlc"] = 8
    return save(tmp_path, plan)


def run_rx(server, monkeypatch, capsys, tmp_path, out, n=3, code=0, condition="test"):
    if not server.session:
        server.manage("connect", index=0, channel=0, mode="listen", bitrate=500000)
    monkeypatch.setattr(ipc, "request", lambda msg, name=None: server.dispatch(msg))
    return command(
        monkeypatch,
        capsys,
        "run",
        "--plan",
        live_plan(tmp_path, n),
        "--session",
        server.session.id,
        "--output",
        out,
        "--condition",
        condition,
        code=code,
    )


def test_full_rx(server, monkeypatch, capsys, tmp_path):
    a = tmp_path / "a"
    b = tmp_path / "b"
    summary = run_rx(server, monkeypatch, capsys, tmp_path, a)
    assert summary["passed"] == 3 and len({r["record_id"] for r in summary["rounds"]}) == 3
    assert (a / "summary.json").is_file()
    copy = command(monkeypatch, capsys, "verify", "--dir", a, "--output", tmp_path / "copy")
    assert not copy["differences"] and copy["passed"] == 3
    run_rx(server, monkeypatch, capsys, tmp_path, b)
    report = command(
        monkeypatch, capsys, "compare", "--base", a, "--candidate", b, "--output", tmp_path / "diff"
    )
    assert report["comparable"] and report["scope"] == "full"
    command(
        monkeypatch,
        capsys,
        "compare",
        "--base",
        a,
        "--candidate",
        a,
        "--output",
        tmp_path / "same",
        code=10,
    )
    s = json.loads((a / "summary.json").read_bytes())
    s.update(result="FAIL", exit_code=9)
    (a / "summary.json").write_text(json.dumps(s))
    checked = command(monkeypatch, capsys, "verify", "--dir", a, "--output", tmp_path / "changed")
    assert checked["passed"] == 3 and "GROUP_RESULT" in checked["differences"]


def test_stop_rx(server, tmp_path, monkeypatch, capsys):
    from conftest import Synthetic

    a = tmp_path / "first"
    b = tmp_path / "bad"
    run_rx(server, monkeypatch, capsys, tmp_path, a)
    ids = []

    def bad(self, first):
        frame = SyntheticReceive(self, first)[0]
        r = server.session.rec
        if r and r.state == "Recording":
            if r.id not in ids:
                ids.append(r.id)
            if len(ids) == 2:
                frame = frame._replace(data=frame.data[:-1], dlc=7)
        return (frame,)

    SyntheticReceive = Synthetic.receive
    monkeypatch.setattr(Synthetic, "receive", bad)
    res = run_rx(server, monkeypatch, capsys, tmp_path, b, code=9)
    assert len(ids) == 2 and res["started"] == 2 and res["rounds"][2]["result"] == "NOT_RUN"
    assert not (b / "round3").exists()
    comp = command(
        monkeypatch,
        capsys,
        "compare",
        "--base",
        a,
        "--candidate",
        b,
        "--output",
        tmp_path / "diff",
        code=9,
    )
    assert comp["scope"] == "prefix" and comp["comparable"]


@pytest.mark.parametrize(
    "fault,exitcode",
    [
        ("lost", 7),
        ("status", 9),
        ("silent", 9),
        ("conflict", 10),
        ("taken", 8),
        ("expired", 8),
        ("interrupt_publish", 130),
        ("disk_publish", 5),
    ],
)
def test_stop_echo(fault, exitcode, monkeypatch, capsys, tmp_path):
    from conftest import until
    from pe_monitor.config import MonitorError
    from pe_monitor.protocol import Frame
    from pe_monitor.service.server import Server
    from test_tx_session import CONNECT, ECHO, Node

    node = Node()
    server = Server(lambda: node, action=ECHO)
    sid = server.manage("connect", **CONNECT, tx_limit=3)["session_id"]
    requests = []
    original = node.transmit_one

    def transmit(task):
        ret = original(task)
        if task.slot == 2 and fault == "status":
            node.response = node.response[:-1] + b"\x02"
        if task.slot == 2 and fault == "silent":
            node.response = None
        return ret

    orig_rx = node.receive

    def receive(seq):
        batch = orig_rx(seq)
        if fault == "conflict" and len(node.calls) == 2 and batch[0].can_id == 1441:
            batch += (Frame(seq + 1, batch[0].ns, 0, 1441, batch[0].data, 7),)
        return batch

    monkeypatch.setattr(node, "transmit_one", transmit)
    monkeypatch.setattr(node, "receive", receive)

    def request(msg, name):
        op = msg["method"]
        slot = msg["params"].get("slot")
        if op == "tx.prepare":
            requests.append(slot)
            if slot == 2 and fault == "expired":
                server.session.grant.expires = 0
            if slot == 2 and fault == "taken":
                other = tmp_path / "other"
                other.mkdir()
                server.manage(
                    "tx.prepare", session=sid, slot=slot, digest=ECHO.digest, output=str(other)
                )
        reply = server.dispatch(msg)
        if op == "tx.commit" and slot == 2 and fault == "lost":
            assert reply["ok"]
            raise MonitorError("提交回执丢失", 7)
        return reply

    monkeypatch.setattr(ipc, "request", request)
    out = tmp_path / "echo"
    if fault in ("interrupt_publish", "disk_publish"):
        from pe_monitor import experiment

        original_write = experiment.write_result

        def publish(path, data):
            if path == out / "round2/evaluation.json":
                if fault == "disk_publish":
                    raise OSError("已收到回显，写入失败")
                raise KeyboardInterrupt()
            original_write(path, data)

        monkeypatch.setattr(experiment, "write_result", publish)
    try:
        result = command(
            monkeypatch,
            capsys,
            "run",
            "--plan",
            EXAMPLES / "echo-demo.json",
            "--session",
            sid,
            "--digest",
            ECHO.digest,
            "--slots",
            "1-3",
            "--output",
            out,
            code=exitcode,
        )
        assert requests == [1, 2] and result["rounds"][2]["result"] == "NOT_RUN"
        assert not (out / "round3").exists()
        until(lambda: not server.session.record_active(), 6)
        assert len(node.calls) == (1 if fault in ("taken", "expired") else 2)
        if fault == "lost":
            rev = command(
                monkeypatch,
                capsys,
                "verify",
                "--dir",
                out,
                "--output",
                tmp_path / "review",
                code=10,
            )
            assert rev["execution"]["exit_code"] == 7 and rev["execution"]["unconfirmed"]
            assert rev["passed"] == 2
        elif fault in ("status", "silent"):
            v = json.loads((out / "round2/event.json").read_bytes())
            assert v["anchor"]["seq"] if fault == "status" else v["anchor"]["seq"] is None
            # 只改第一轮的单次报告。复算仍按原件，必须说明与原报告的差异。
            single = out / "round1/result.json"
            saved = json.loads(single.read_bytes())
            if fault == "status":
                saved["result"] = "FAIL"
            else:
                saved["rx"]["seq"] += 1
            single.write_text(json.dumps(saved))
            rev = command(
                monkeypatch, capsys, "verify", "--dir", out, "--output", tmp_path / "review", code=9
            )
            assert rev["rounds"][0]["result"] == "PASS"
            assert rev["differences"] == ["round1.tx"]
        elif fault in ("interrupt_publish", "disk_publish"):
            assert (result["started"], result["completed"], result["passed"]) == (2, 1, 1)
            second = result["rounds"][1]
            assert second["result"] == "ERROR" and second["exit_code"] == exitcode
            assert second["slot"] == 2 and second["calls"] == 1
            single = json.loads((out / "round2/result.json").read_bytes())
            for key in ("task_id", "record_id", "commit_request_id"):
                assert second["execution"][key] == single[key]
            assert result["rounds"][2]["calls"] == 0
    finally:
        server.session.stop.set()
        server.session.rx.join(4)
        server.session.process.join(4)
        if server.session.rec:
            server.session.rec.thread.join(4)


@pytest.mark.parametrize("error", [7, 130, 8, 3])
def test_stop_before_request(server, error, tmp_path, capsys, monkeypatch):
    from pe_monitor.config import MonitorError

    server.manage("connect", channel=0, index=0, mode="listen", bitrate=500000)
    calls = []

    def request(msg, name):
        calls.append(msg["method"])
        if msg["method"] == "status":
            if error == 130:
                raise KeyboardInterrupt()
            if error == 8:
                reply = server.dispatch(msg)
                reply["service_id"] = "new"
                return reply
            raise MonitorError("设备未就绪", error)
        return server.dispatch(msg)

    monkeypatch.setattr(ipc, "request", request)
    out = tmp_path / "conflict"
    s = command(
        monkeypatch,
        capsys,
        "run",
        "--plan",
        live_plan(tmp_path),
        "--session",
        server.session.id,
        "--output",
        out,
        code=error,
    )
    assert s["started"] == 0 and "record.start" not in calls


def test_compare_delta():
    from pe_monitor.comparison import compare_metrics

    def metric(ns):
        return dict(
            checks=dict(rule=dict(counts={}, metrics=dict(max_silence_ns=ns), first_violation=None))
        )

    row = compare_metrics(metric(16000000), metric(32000000))[0]
    assert row["delta"] == 16000000 and row["unit"] == "ns"


def test_same_instant_clipped_and_missing_byte(tmp_path, capsys, monkeypatch):
    path = recording(
        tmp_path / "events", ns=[0, 0, 10_000_000], data=[bytes(1), b"\x00\x81", bytes(2)]
    )

    def locate(name, *selector, code=0):
        return command(
            monkeypatch,
            capsys,
            "locate",
            "--file",
            path,
            *selector,
            "--before-ms",
            0,
            "--after-ms",
            0,
            "--output",
            tmp_path / name,
            code=code,
        )

    assert locate("same", "--seq", 1)["frames"] == 2
    args = ["--id", "0xe0", "--frame", "std-data", "--byte", 1, "--mask", 128]
    info = locate("unknown", *args, "--value", 128, code=10)
    assert info["first_unknown_seq"] == 1 and info["anchor"]["seq"] == 2
    locate("invalid", *args, "--value", 1, code=2)
    locate("mixed", "--seq", 1, "--frame", "std-data", code=2)
    locate("missing", "--id", 225, "--frame", "std-data", code=4)


def test_time_silence_and_priority(tmp_path, capsys, monkeypatch):
    plan = rx()
    plan["checks"][0]["max_silence_ms"] = 50
    p = save(tmp_path, plan)

    def run(name, code):
        target = tmp_path / name
        command(
            monkeypatch,
            capsys,
            "verify",
            "--input",
            target.with_suffix(".db"),
            "--plan",
            p,
            "--output",
            target,
            code=code,
        )
        return json.loads((target / "round1/evaluation.json").read_bytes())

    recording(tmp_path / "empty.db", ticks=[])
    empty = run("empty", 9)
    assert empty["event"]["ns"] == 100000000 and empty["event"]["seq"] is None
    assert empty["checks"]["len"]["exit_code"] == 10
    assert empty["context"]["exit_code"] == 10 and empty["context"]["frames"] == 0
    recording(tmp_path / "gap.db", skip=(1,), data=[bytes(8)] * 3)
    incomplete = run("gap", 6)
    assert incomplete["first_gap"] == 2
    assert incomplete["checks"]["len"]["first_violation"]["seq"] == 1
    recording(tmp_path / "tail.db")
    tail = run("tail", 9)
    assert (
        tail["event"]["ns"] == 70000000
        and tail["context"]["complete"]
        and tail["context"]["frames"] == 0
    )
    recording(
        tmp_path / "rollback.db",
        ns=[10_000_000, 90_000_000, 60_000_000],
        data=[bytes(7), bytes(8), bytes(7)],
    )
    rollback = run("rollback", 9)
    assert rollback["checks"]["len"]["first_violation"]["seq"] == 2
    assert rollback["context"]["reason"] == "INVALID_TIME"


def test_wrong_group_and_swapped_files(server, tmp_path, capsys, monkeypatch):
    import shutil

    a, b = tmp_path / "a", tmp_path / "b"
    run_rx(server, monkeypatch, capsys, tmp_path, a, condition="one")
    run_rx(server, monkeypatch, capsys, tmp_path, b, condition="two")
    comparison = command(
        monkeypatch,
        capsys,
        "compare",
        "--base",
        a,
        "--candidate",
        b,
        "--output",
        tmp_path / "diff",
        code=10,
    )
    assert "condition" in {item["field"] for item in comparison["blockers"]}
    shutil.copyfile(a / "round3/record/capture.sqlite", a / "round1/record/capture.sqlite")
    v = command(monkeypatch, capsys, "verify", "--dir", a, "--output", tmp_path / "swap", code=6)
    assert v["rounds"][0]["reason"] == "EVIDENCE_MISMATCH" and v["rounds"][1]["exit_code"] == 0
    original = json.loads((b / "plan.json").read_bytes())
    original["checks"][1]["dlc"] = 7
    (b / "plan.json").write_text(json.dumps(original))
    check = command(monkeypatch, capsys, "verify", "--dir", b, "--output", tmp_path / "bad", code=6)
    assert check["reason"] == "MANIFEST_MISMATCH"


def test_disk_and_interruption(server, tmp_path, capsys, monkeypatch):
    from pe_monitor import experiment

    original = experiment.write_result

    def fail(path, data):
        if path.name == "evaluation.json":
            raise OSError("磁盘写满")
        original(path, data)

    monkeypatch.setattr(experiment, "write_result", fail)
    out = tmp_path / "disk"
    r = run_rx(server, monkeypatch, capsys, tmp_path, out, code=5)
    assert r["started"] == 1 and not (out / "round2").exists()
    assert (out / "round1/record/capture.sqlite").exists()
    before = (out / "summary.json").read_bytes()
    run_rx(server, monkeypatch, capsys, tmp_path, out, code=5)
    assert before == (out / "summary.json").read_bytes()
    monkeypatch.setattr(experiment, "write_result", original)

    def interrupt(msg, name):
        if msg["method"] == "record.status":
            raise KeyboardInterrupt()
        return server.dispatch(msg)

    monkeypatch.setattr(ipc, "request", interrupt)
    out = tmp_path / "stop"
    v = command(
        monkeypatch,
        capsys,
        "run",
        "--plan",
        live_plan(tmp_path),
        "--session",
        server.session.id,
        "--output",
        out,
        code=130,
    )
    assert v["started"] == 1 and v["rounds"][0]["pending"]
    assert server.session.state == "Monitoring" and not (out / "round2").exists()
    server.session.rec.thread.join(3)
    assert server.session.rec.state == "Complete"


def test_legacy_and_config(server, tmp_path, capsys, monkeypatch):
    session = server.manage("connect", index=0, channel=0, mode="listen", bitrate=500000)[
        "session_id"
    ]
    calls = []

    def legacy(msg, name):
        calls.append(msg["method"])
        response = server.dispatch(msg)
        if msg["method"] == "hello":
            response["result"]["capabilities"].pop("tx_v1")
        if msg["method"] == "status":
            response["result"].pop("tx")
        return response

    monkeypatch.setattr(ipc, "request", legacy)
    p = live_plan(tmp_path, n=1)
    command(
        monkeypatch, capsys, "run", "--plan", p, "--session", session, "--output", tmp_path / "ok"
    )
    assert calls.count("record.start") == 1
    config = json.loads(p.read_bytes())
    for key, value in (("bitrate", "250k"), ("channel", 1), ("index", 1), ("mode", "normal")):
        bad = save(tmp_path, dict(config, bus=dict(config["bus"], **{key: value})))
        r = command(
            monkeypatch,
            capsys,
            "run",
            "--plan",
            bad,
            "--session",
            session,
            "--output",
            tmp_path / key,
            code=8,
        )
        assert r["actual"][key] != r["expected"][key] and r["started"] == 0
    assert calls.count("record.start") == 1 and not any(x.startswith("tx.") for x in calls)


@pytest.mark.parametrize("code", [7, 3, 130, 9])
def test_summary_failure_preserves_primary(tmp_path, monkeypatch, code):
    from pe_monitor import experiment

    def fail(*args):
        raise OSError("写入失败")

    monkeypatch.setattr(experiment, "write_result", fail)
    reply = experiment.publish_summary(tmp_path, experiment.outcome(code, "ORIGINAL"))
    assert reply["exit_code"] == (5 if code == 9 else code)
    assert reply["result_file_error"]


def test_final_service_check(tmp_path, monkeypatch):
    from types import SimpleNamespace

    from pe_monitor.capture import capture_record
    from pe_monitor.client import Client
    from pe_monitor.config import MonitorError
    from test_tx_session import ECHO

    calls = []

    def moved(msg, name):
        method = msg["method"]
        calls.append(method)
        return dict(
            ok=True,
            service_id="b",
            result=dict(state="Monitoring", session="s", capabilities=dict(tx_v1=True)),
        )

    monkeypatch.setattr(ipc, "request", moved)
    with pytest.raises(MonitorError) as exc:
        capture_record(Client(), "s", tmp_path / "a", 1, expected_service="a")
    assert exc.value.code == 8
    with pytest.raises(MonitorError) as exc:
        cli.run_tx(
            SimpleNamespace(
                op="run", session="s", slot=1, digest=ECHO.digest, output=tmp_path / "b"
            ),
            expected_service="a",
        )
    assert exc.value.code == 8 and calls == ["status", "hello"]


def test_context_not_enough_history_and_invalid_input(tmp_path, monkeypatch, capsys):
    src = recording(tmp_path / "db", ns=[90_000_000, 20_000_000, 100_000_000])
    result = command(
        monkeypatch,
        capsys,
        "locate",
        "--file",
        src,
        "--seq",
        1,
        "--before-ms",
        0,
        "--after-ms",
        0,
        "--output",
        tmp_path / "bad",
        code=10,
    )
    assert result["invalid_seq"] == 2 and not (tmp_path / "bad/frames.jsonl").exists()
    plan = rx()
    plan["checks"][0]["can_id"] = 225
    command(monkeypatch, capsys, "preview", "--plan", save(tmp_path, plan), code=2)
    plan = rx()
    plan["checks"][0]["max_silence_ms"] = 0.0000001
    command(monkeypatch, capsys, "preview", "--plan", save(tmp_path, plan), code=2)


def test_empty_context_full_seconds(tmp_path, capsys, monkeypatch):
    import sqlite3

    path = recording(tmp_path / "f", ns=[0, 3_000_000_000, 8_000_000_000])
    db = sqlite3.connect(path)
    meta = json.loads(db.execute("SELECT metadata FROM session").fetchone()[0])
    meta.update(duration=30, end_ns=30_000_000_000, deadline_ns=30_000_000_000)
    db.execute("UPDATE session SET metadata=?", (json.dumps(meta),))
    db.commit()
    db.close()
    value = command(
        monkeypatch,
        capsys,
        "locate",
        "--file",
        path,
        "--seq",
        2,
        "--before-ms",
        10000,
        "--after-ms",
        5000,
        "--output",
        tmp_path / "indexed",
        code=10,
    )
    assert value["missing_before_ns"] == 7_000_000_000
    assert value["start_ns"] == 0 and value["end_ns"] == 8_000_000_000 and value["frames"] == 3


def test_check_multiple_timebases(tmp_path):
    import sqlite3

    from pe_monitor.checks import check_many, make_rule
    from pe_monitor.storage.reader import Capture

    path = recording(tmp_path / "db")
    db = sqlite3.connect(path)
    db.execute("UPDATE frames SET valid=0,can_id=225 WHERE seq=2")
    db.commit()
    db.close()
    with Capture.open(path, view="raw") as src:
        rules = {
            "period": make_rule(
                "period", 224, "std-data", expected_ms=20, tolerance_ms=1, min_intervals=1
            )
        }
        result = check_many(rules, src.timed(from_seq=1), src.provenance(), {})
    assert result["period"]["exit_code"] == 10 and result["period"]["reason"] == "SEGMENT_BREAK"


def test_threshold_pairs(tmp_path, server, monkeypatch, capsys):
    """用手工时间表检验比较入口，16→32 只列变化，16→51 命中门限。"""
    import sqlite3
    from pe_monitor import capture

    sid = server.manage("connect", channel=0, mode="listen", bitrate=500000, index=0)["session_id"]
    monkeypatch.setattr(ipc, "request", lambda msg, name: server.dispatch(msg))
    plan = rx(3)
    plan["checks"][0]["max_silence_ms"] = 50
    p = save(tmp_path, plan)
    samples = iter([16, 16, 16, 32, 32, 32, 32, 51])

    def capture_input(client, session, output, duration, **kwargs):
        gap = next(samples)
        output.mkdir()
        times = list(range(0, 100, gap))
        path = recording(
            output / "capture.sqlite",
            ticks=times,
            record=output.parent.parent.name + output.parent.name,
            ns=[t * 1000000 for t in times],
        )
        db = sqlite3.connect(path)
        meta = json.loads(db.execute("select metadata from session").fetchone()[0])
        meta["session_id"] = session
        db.execute("update session set metadata=?", (json.dumps(meta),))
        db.commit()
        db.close()
        return dict(
            result="CAPTURED",
            reason="SEALED",
            exit_code=0,
            record_id=meta["record_id"],
            session_id=session,
        )

    monkeypatch.setattr(capture, "capture_record", capture_input)
    for name in ("baseline", "new", "late"):
        command(
            monkeypatch,
            capsys,
            "run",
            "--plan",
            p,
            "--session",
            sid,
            "--condition",
            "fixture",
            "--output",
            tmp_path / name,
            code=9 if name == "late" else 0,
        )
    for name, scope, code in (("new", "full", 0), ("late", "prefix", 9)):
        out = tmp_path / ("diff-" + name)
        report = command(
            monkeypatch,
            capsys,
            "compare",
            "--base",
            tmp_path / "baseline",
            "--candidate",
            tmp_path / name,
            "--output",
            out,
            code=code,
        )
        assert report["scope"] == scope
        paired = json.loads((out / "comparison.json").read_bytes())["pairs"]
        values = [
            next(m for m in item["metrics"] if m["metric"] == "max_silence_ns") for item in paired
        ]
        assert (
            values[0]["base"] == 16000000
            and values[0]["candidate"] == 32000000
            and values[0]["delta"] == 16000000
        )
        if code == 9:
            assert len(values) == 2 and values[1]["candidate"] == 51000000
