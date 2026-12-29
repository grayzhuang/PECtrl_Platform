"""原始序列人工构造，元数据和时标均独立于正式写入器。"""

import json
import sqlite3
import sys

import pytest
from pe_monitor import cli
from pe_monitor.api import Capture
from pe_monitor.config import MonitorError

KEY = dict(can_id=224, frame="std-data")


def fixture_db(path, ticks, data=None, *, ns=None, valid=True, skip=()):
    count = len(ticks)
    meta = dict(
        schema_version=2,
        decoder=None,
        session_id="s",
        record_id="r",
        channel=0,
        bitrate=500000,
        tick_ns=100000,
        complete=True,
        state="Complete",
        start_seq=1,
        end_seq=count,
        committed_frames=count,
        start_ns=0,
        end_ns=100000000,
        deadline_ns=100000000,
    )
    db = sqlite3.connect(path)
    with db:
        db.execute("CREATE TABLE session(metadata text)")
        db.execute("INSERT INTO session VALUES (?)", (json.dumps(meta),))
        db.execute(
            "CREATE TABLE frames(seq integer primary key, ns, channel,can_id,data,dlc,extended,remote,timestamp,valid)"
        )
        for i, t in enumerate(ticks):
            if i in skip:
                continue
            row = data[i] if data else bytes(7)
            db.execute(
                "INSERT INTO frames VALUES (?,?,?,?,?,?,?,?,?,?)",
                (i + 1, ns[i] if ns else i * 10000000, 0, 224, row, len(row), 0, 0, t, valid),
            )
    db.close()
    return Capture.open(path, view="raw")


def test_presence_and_length(tmp_path):
    with fixture_db(
        tmp_path / "p", [1, 2, 3], [bytes(n) for n in (7, 8, 7)], ns=[10000000, 30000000, 60000000]
    ) as src:
        assert src.check("presence", **KEY, max_silence_ms=40)["result"] == "PASS"
        r = src.check("presence", **KEY, max_silence_ms=39)
        assert r["exit_code"] == 9 and r["first_violation"]["gap_ns"] == 40000000
        r = src.check("length", **KEY, dlc=7)
        assert r["counts"]["violations"] == 1 and r["first_violation"]["seq"] == 2
        assert src.check("presence", can_id=224, frame="ext-data")["exit_code"] == 9
    with fixture_db(tmp_path / "empty", []) as src:
        assert src.check("presence", **KEY)["exit_code"] == 9
        assert src.check("length", **KEY, dlc=7)["exit_code"] == 10


@pytest.mark.parametrize("middle_ns", [90000000, None])
def test_whole_record_includes_bad_host_time(tmp_path, middle_ns):
    with fixture_db(
        tmp_path / "bad-time",
        [1, 101, 201],
        [bytes(n) for n in (7, 8, 7)],
        ns=[10000000, middle_ns, 60000000],
    ) as src:
        r = src.check("length", **KEY, dlc=7)
        assert r["result"] == "FAIL" and r["first_violation"]["seq"] == 2
        assert r["counts"] == dict(scanned=3, matched=3, violations=1)
        assert src.check("presence", **KEY, max_silence_ms=100)["exit_code"] == 10


def test_period(tmp_path):
    args = dict(**KEY, expected_ms=10, tolerance_ms="0.2")
    with fixture_db(tmp_path / "a", [100, 198, 300, 403]) as src:
        r = src.check("period", **args)
        assert r["exit_code"] == 9 and r["counts"]["violations"] == 1
        assert r["first_violation"]["previous_seq"] == 3
        assert r["first_violation"]["seq"] == 4
        assert r["first_violation"]["interval_ns"] == 10300000
        for bad in ("1e-7", "0.100000000000000000000001", "NaN", 10, -1):
            with pytest.raises(MonitorError):
                src.check("period", **KEY, expected_ms=10, tolerance_ms=bad)
    for i, (times, valid) in enumerate(
        [([1, 101], True), ([1, 101, 201], False), ([1, 101, 1, 101], True)]
    ):
        with fixture_db(tmp_path / str(i), times, valid=valid) as src:
            assert src.check("period", **args)["exit_code"] == 10


def test_counter(tmp_path):
    args = dict(**KEY, byte=4, modulus=256, step=1)
    values = [bytes(4) + bytes([v]) for v in [254, 255, 0, 1, 1, 3]]
    with fixture_db(tmp_path / "count", range(6), values) as src:
        r = src.check("counter", **args)
        assert r["exit_code"] == 9
        assert [r["counts"][k] for k in ("increments", "wraps", "repeats", "jumps")] == [2, 1, 1, 1]
        assert r["first_violation"]["seq"] == 5
    with fixture_db(tmp_path / "short", [1, 2], [bytes(5), bytes(4)]) as src:
        assert src.check("counter", **args)["exit_code"] == 10
    with fixture_db(tmp_path / "lost", range(6), values, skip=[2]) as src:
        assert src.check("counter", **args)["exit_code"] == 6


def test_check_cli(tmp_path, monkeypatch, capsys):
    p = tmp_path / "a"
    fixture_db(p, [1, 2]).close()
    argv = [
        "pe-monitor",
        "check",
        "length",
        "--file",
        str(p),
        "--frame",
        "std-data",
        "--id",
        "0xE0",
        "--json",
        "--dlc",
    ]
    for opts, code in [
        (["8"], 9),
        (["7"], 0),
        (["-1"], 2),
        ([], 2),
        (["7", "--byte", "3"], 2),
        (["7", "--bogus"], 2),
    ]:
        monkeypatch.setattr(sys, "argv", argv + opts)
        assert cli.main() == code
        assert json.loads(capsys.readouterr().out)["exit_code"] == code


def test_types_and_gaps(tmp_path):
    p = tmp_path / "frames"
    fixture_db(p, [100, 200, 300, 400]).close()
    db = sqlite3.connect(p)
    with db:
        db.execute("update frames set extended=1,dlc=3,data=? where seq=2", (bytes(3),))
        db.execute("update frames set remote=1,dlc=6,data=? where seq=3", (b"",))
    with Capture.open(p, view="raw") as src:
        for kind, dlc, count in [("std-data", 7, 2), ("ext-data", 3, 1), ("std-rtr", 6, 1)]:
            r = src.check("length", can_id=224, frame=kind, dlc=dlc)
            assert r["counts"]["matched"] == count and r["result"] == "PASS"
        with pytest.raises(MonitorError):
            src.check("counter", can_id=224, frame="std-rtr", byte=1, modulus=16, step=1)
    with db:
        db.execute("delete from frames where seq=2")
    db.close()
    with Capture.open(p, view="raw") as src:
        r = src.check("length", **KEY, dlc=8)
        assert r["exit_code"] == 6 and r["first_gap"] == 2 and r["first_violation"]["seq"] == 1


def test_silence_edges_and_outside(tmp_path):
    with fixture_db(
        tmp_path / "n",
        [1, 2, 3],
        [bytes([x]) for x in [4, 5, 6]],
        ns=[20000000, 70000000, 90000000],
    ) as src:
        r = src.check("presence", **KEY, max_silence_ms=49)
        assert r["first_violation"]["seq"] == 2 and r["exit_code"] == 9
        r = src.check("counter", **KEY, byte=0, modulus=6, step=1)
        assert r["first_violation"]["seq"] == 3 and r["counts"]["outside"] == 1
        for invalid in (dict(byte=8, step=1, modulus=256), dict(byte=1, step=2, modulus=2)):
            with pytest.raises(MonitorError):
                src.check("counter", **KEY, **invalid)
    with fixture_db(tmp_path / "head", [4, 5], ns=[80000000, 90000000]) as src:
        r = src.check("presence", **KEY, max_silence_ms=25)
        assert r["first_violation"]["seq"] == 1
