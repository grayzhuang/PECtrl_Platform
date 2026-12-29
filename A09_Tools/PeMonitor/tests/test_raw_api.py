"""原始文件与在线窗口共用的独立测试向量。"""

import builtins
import csv
import hashlib
import json
import sqlite3
import sys
import time
from collections import deque

import pytest
from conftest import until
from pe_monitor import cli
from pe_monitor.api import Capture, MonitorClient, collect, pages
from pe_monitor.config import MonitorError, doctor
from pe_monitor.core.monitor import Monitor
from pe_monitor.gui.main_window import Feed
from pe_monitor.hardware.replay import ReplaySource
from pe_monitor.protocol import Frame, classify
from pe_monitor.storage.recorder import Recorder


def save(path, rows, profile=None):
    rec = Recorder(
        path,
        profile,
        {"source": "synthetic", "session_id": "S", "bitrate": 500000, "tick_ns": 100000},
    )
    rec.thread.start()
    assert rec.ready.wait(2)
    rec.begin(rows[0].seq if rows else 1, 0)
    if rows:
        assert rec.queue.put(tuple(rows))
    rec.finish(rows[-1].seq if rows else 0)
    rec.thread.join(3)
    assert rec.status()["complete"]
    return path / "capture.sqlite"


def sample(seq, data=b"\x01", can_id=320, **kw):
    return Frame(seq, seq * 10000000, 0, can_id, data, len(data), **kw)


def replace_metadata(path, mutate):
    with sqlite3.connect(path) as db:
        info = json.loads(db.execute("SELECT metadata FROM session").fetchone()[0])
        mutate(info)
        db.execute("UPDATE session SET metadata=?", (json.dumps(info),))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_raw_no_parser(tmp_path, server, monkeypatch):
    monkeypatch.setenv("PE_MONITOR_CONFIG", str(tmp_path / "none"))
    real = builtins.__import__

    def block(name, *args, **kw):
        if name.split(".")[0] == "cantools":
            raise ImportError(name)
        return real(name, *args, **kw)

    monkeypatch.setattr(builtins, "__import__", block)
    result = doctor()
    assert result["raw_available"] and "sdk_error" in result and result["profile_errors"]["demo"]
    with pytest.raises(MonitorError, match="dbc"):
        server.manage("connect", channel=0, mode="listen", profile="demo")
    server.manage("connect", channel=0, mode="listen")
    s = server.session
    s.start_record(tmp_path / "log", 0.15)
    until(lambda: not s.record_active())
    for op in ("faults", "recent"):
        with pytest.raises(MonitorError, match="RAW"):
            server.query(s, op, session=s.id)
    path = tmp_path / "log/capture.sqlite"
    with Capture.open(path) as c:
        assert c.info["decoder"] is None
        assert c.analyze()["frames_saved"] > 0
        assert c.export_csv(tmp_path / "csv")["record_complete"]
    replay = ReplaySource()
    replay.open(path)
    replay.receive(replay.duration)
    assert replay.monitor.seq == s.rec.end_seq
    replay.close()


def test_raw_types_timing(tmp_path):
    rows = [
        sample(i, bytes([b]), timestamp=t, valid=True)
        for i, (b, t) in enumerate(zip([0, 1, 3, 3], [100, 200, 301, 5], strict=True), 1)
    ]
    rows += [
        sample(5, b"\xff\x01", timestamp=105, valid=True),
        sample(6, b""),
        sample(7, extended=True),
        sample(8, b"", remote=True)._replace(dlc=8),
        sample(9, b"", 123),
        sample(10, b"\x02")._replace(dlc=3),
    ]
    with Capture(save(tmp_path / "raw", rows)) as c:
        result = c.inspect()
        assert len(result["groups"]) == 4 and result["counts"]["scanned"] == 10
        assert result["decode_counts"] == {"not_requested": 9, "malformed": 1}
        group = c.inspect(can_id=320, frame="std-data")["groups"][0]
        assert group["count"] == 7 and group["time_source"] == "mixed" and group["mean_us"] is None
        assert group["bytes"]["B0"] == {
            "min": 0,
            "max": 255,
            "samples": 5,
            "distinct": 4,
            "changes": 2,
            "first_change_seq": 2,
            "bit_flips": [1, 1, 0, 0, 0, 0, 0, 0],
            "change_mask": 3,
        }
        device = group["by_source"]["device"]
        assert device["histogram_us"] == {10000: 2, 10100: 1}
        assert device["p95_us"] == device["p99_us"] == 10100
        assert result["groups"][1]["mean_us"] is None
        assert result["groups"][2]["bytes"] == {}
    with Capture(save(tmp_path / "host", [sample(i)._replace(ns=9) for i in (1, 2)])) as c:
        g = c.discover()["groups"][0]
        assert g["time_source"] == "host" and g["mean_us"] == 0


@pytest.mark.parametrize("version", [1, 2])
def test_archive_views(tmp_path, profile, monkeypatch, version):
    path = save(tmp_path / "rec", [sample(1, bytes(8))], profile)

    def convert(m):
        if version == 1:
            m["schema_version"] = 1
            m.update(m.pop("decoder"))

    replace_metadata(path, convert)
    sha = digest(path)
    with Capture(path) as c:
        assert c.analyze()["decode_counts"] == {"decoded": 1}
    with monkeypatch.context() as mp:
        mp.setitem(sys.modules, "cantools", None)
        with Capture(path) as c:
            assert c.profile is None and c.warning and c.integrity()["record_complete"]
    assert sha == digest(path)

    def corrupt(m):
        (m if version == 1 else m["decoder"])["dbc_hash"] = "bad"

    replace_metadata(path, corrupt)
    with pytest.raises(MonitorError) as exc:
        Capture(path)
    assert exc.value.code == 5
    with Capture.open(path, "raw") as c:
        assert c.profile is None and len(list(c.iter_frames())) == 1
    replace_metadata(path, lambda m: m.update(schema_version=3))
    with pytest.raises(MonitorError, match="未知记录格式"):
        Capture(path, "raw")


@pytest.mark.parametrize("version", [1, 2])
def test_seq_and_events(tmp_path, profile, version, monkeypatch, capsys):
    rows = [sample(i, bytes([i]), 225 if i % 2 else 224) for i in range(45, 49)]
    path = save(tmp_path / "rec", rows, profile)
    if version == 1:

        def convert(m):
            m["schema_version"] = 1
            m.update(m.pop("decoder"))

        replace_metadata(path, convert)
    with sqlite3.connect(path) as db:
        db.executemany(
            "INSERT INTO events VALUES(?,?,?)", [(f.seq, f.ns, str(f.seq)) for f in rows]
        )
    sha = digest(path)
    cmd = [
        "pe-monitor",
        "frames",
        "--file",
        str(path),
        "--from-seq",
        "45",
        "--to-seq",
        "48",
        "--id",
        "0xE0",
        "--raw",
        "--json",
    ]
    monkeypatch.setattr(sys, "argv", cmd)
    assert cli.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert [x["seq"] for x in result["rows"]] == [46, 48] and not result["gap"]
    feed = Feed(path, 1, None, "raw")
    status = feed.poll(("locate", 46))[0]
    assert status["located"]["data"] == "2E" and status["received"] == 1
    assert status["record"]["bitrate"] == 500000
    feed.close()
    with Capture.open(path, view="raw") as c:
        assert list(c.iter_frames(from_seq=45, to_seq=48)) == rows
        assert [x.seq for x in c.iter_frames(can_id=224)] == [46, 48]
        c.export_csv(tmp_path / "csv", 0.01, 0.02)
        with pytest.raises(FileExistsError):
            c.export_csv(tmp_path / "csv")
    for name in ("frames", "events"):
        with (tmp_path / f"csv/{name}.csv").open(encoding="utf-8-sig") as fp:
            data = list(csv.reader(fp))
            assert [x[0] for x in data[1:]] == ["46", "47"]
    assert sha == digest(path)
    with sqlite3.connect(path) as db:
        db.execute("delete from frames where seq=47")
    assert cli.main() == 6
    result = json.loads(capsys.readouterr().out)
    assert result["first_gap"] == 47 and [x["seq"] for x in result["rows"]] == [46, 48]
    with Capture(path, "raw") as c:
        assert not c.analyze()["record_complete"]
        c.export_csv(tmp_path / "broken")
    info = json.loads((tmp_path / "broken/metadata.json").read_text("utf-8"))
    assert not info["complete"] and info["first_gap"] == 47 and info["source_complete_declared"]


class Frozen:
    def __init__(self):
        self.monitor = Monitor(None)
        self.monitor.update(
            [sample(i, can_id=320 if i <= 512 else 123)._replace(ns=1) for i in range(1, 514)]
        )
        self.calls = 0

    def query(self, op, **args):
        if op == "hello":
            return {"capabilities": {"raw": True}}
        assert args.pop("session") == "sid"
        if op == "status":
            return self.monitor.snapshot()
        assert op == "frames"
        self.calls += 1
        page = self.monitor.read_since("frames", now=args.pop("as_of_ns", None), **args)
        if self.calls == 1:
            self.monitor.update([sample(514, can_id=123)._replace(ns=1)])
        return page


def test_window_pages():
    c = Frozen()
    result = collect(pages(c, "frames", session="sid", ids=[123], as_of_ns=2))
    assert c.calls == 2 and result["through_seq"] == 513 and result["rows"][0]["seq"] == 513
    assert len(result["rows"]) == 1 and not result["gap"]
    c = Frozen()
    with MonitorClient.attach("sid", client=c) as source:
        assert [f.seq for f in source.iter_frames(123, from_seq=1, to_seq=513)] == [513]
        assert source.window["through_seq"] == 513
        result = source.inspect(123, duration=0.035)
        assert not result["groups"] and result["counts"]["scanned"] == 0
        c.monitor.raw = deque(list(c.monitor.raw)[-5:], maxlen=5)
        data = source.frames(from_seq=1, to_seq=514)
        assert data["gap"] == [1, 509]
        assert source.frames(from_seq=512, to_seq=515)["truncated"]
        c.monitor.update([sample(516)._replace(ns=time.monotonic_ns())])
        assert source.frames(from_seq=515, to_seq=516)["gap"] == [515, 515]


def test_decode_boundary(profile, monkeypatch):
    frames = [
        sample(1, bytes(8)),
        sample(2),
        sample(3, can_id=1),
        sample(4, extended=True),
        sample(5)._replace(dlc=0),
    ]
    assert [classify(f, profile)[0] for f in frames] == [
        "decoded",
        "length_mismatch",
        "unmapped",
        "not_applicable",
        "malformed",
    ]
    m = Monitor(profile)
    m.update(frames[:1])

    def broken(f):
        raise RuntimeError("错误样本")

    monkeypatch.setattr(profile, "decode", broken)
    m.update(frames[1:] + [sample(6, bytes(8)), sample(7, bytes(8))])
    assert (
        len(m.raw) == 7
        and m.decode_error
        and m.seq == 7
        and sum("解码已停用" in detail for _, _, detail in m.events) == 1
    )
    assert all(x["quality"] == "Invalid" for x in m.snapshot()["signals"].values())


def test_resource_limit():
    m = Monitor(None)
    m.update([sample(i, can_id=i, extended=True)._replace(ns=i) for i in range(1, 4099)])
    stats = m.statistics()
    assert (
        len(stats["intervals"]) == 4096
        and not stats["statistics_complete"]
        and stats["unclassified"] == 2
    )
    assert m.seq == 4098 and len(m.raw) == 4098


def test_full_batch(tmp_path):
    # 512 帧为当前适配器单次接收上限，交错长度、扩展位与时标。
    frames = [
        sample(i, bytes([i % 256]) * (i % 9), extended=i % 2 == 0, timestamp=i * 20, valid=True)
        for i in range(1, 513)
    ]
    with Capture(save(tmp_path / "full", frames)) as cap:
        assert cap.integrity()["record_complete"]
        assert list(cap.iter_frames()) == frames
