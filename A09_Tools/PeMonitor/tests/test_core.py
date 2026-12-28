import ctypes as c
import json
import sqlite3
import time
from concurrent.futures import ThreadPoolExecutor

import pytest
from conftest import until
from pe_monitor.config import MonitorError
from pe_monitor.core.monitor import Monitor
from pe_monitor.hardware import zlg_vci as hw
from pe_monitor.hardware.replay import ReplaySource
from pe_monitor.protocol import Frame
from pe_monitor.storage.reader import Capture
from pe_monitor.storage.recorder import BatchQueue


def sample(n, ms, hb):
    return Frame(n, int(ms * 1e6), 0, 320, bytes([156, 255, 200, 0, hb, 0, 5, 0]), 8)


def test_clock_and_expiry(profile):
    m = Monitor(profile)
    m.update([sample(i + 1, i * 10, v) for i, v in enumerate([254, 255, 0, 0, 3])])
    assert m.snapshot(40_000_000)["heartbeat"] == {
        "value": 3,
        "repeated": 1,
        "discontinuities": 1,
        "progress_age_ms": 0,
    }
    assert m.snapshot(139_999_999)["signals"]["Ramp"]["value"] == -1
    assert m.snapshot(140_000_000)["signals"]["Ramp"]["quality"] == "Stale"
    assert m.snapshot(40_000_000, True)["signals"]["Beat"]["quality"] == "Disconnected"
    assert m.statistics()["intervals"]["STD:140"]["p99_us"] == 10000
    assert Monitor(profile).snapshot(0)["signals"]["Ramp"]["quality"] == "NotSeen"


def test_unverified_and_reset(profile):
    frames = [
        sample(i, 100, i)._replace(valid=True, timestamp=t) for i, t in enumerate([100, 110, 1, 3], 1)
    ]
    m = Monitor(profile, 100000)
    m.update(frames)
    stat = m.statistics()["intervals"]["STD:140"]
    assert stat["segments"] == 2 and stat["mean_us"] == 600
    host = Monitor(profile)
    host.update(frames)
    assert host.statistics()["intervals"]["STD:140"]["max_us"] == 0


def test_filters_and_cursor(profile):
    m = Monitor(profile)
    m.update(
        [
            sample(1, 0, 1),
            sample(2, 1, 2)._replace(extended=True),
            sample(3, 2, 3)._replace(remote=True),
            sample(4, 3, 4)._replace(dlc=5),
            sample(5, 4, 5)._replace(can_id=321),
        ]
    )
    assert m.snapshot(4_000_000)["heartbeat"]["value"] == 1
    assert len(m.read_since("frames", now=4_000_000)["rows"]) == 5
    m.update([sample(6, 70000, 6)])
    page = m.read_since("frames", after_seq=1, now=70_000_000_000)
    assert page["gap"] == [2, 5]
    assert m.read_since("frames", after_seq=1, now=70_000_000_000) == page
    assert m.read_since("recent", now=70_000_000_000)["rows"][0][0] == 6


def test_queue():
    q = BatchQueue(2)
    assert q.put((1, 2))
    assert not q.put((3,))
    assert q.get() == (1, 2) and q.lost == 1 and q.peak == 2


class FakeSdk:
    def __init__(self, fail):
        self.fail = fail
        self.closes = 0

    def VCI_OpenDevice(self, *a):
        assert a == (4, 0, 0)
        return self.fail != "open"

    def VCI_ReadBoardInfo(self, d, i, p):
        p._obj.channels = 2
        return self.fail != "info"

    def VCI_InitCAN(self, d, i, ch, p):
        assert bytes(p._obj)[12:] == bytes([1, 0, 20, 1])
        return self.fail != "init"

    def VCI_StartCAN(self, *a):
        return self.fail != "start"

    def VCI_Receive(self, d, i, ch, data, n, ms):
        assert (n, ms) == (512, 10)
        data[0].length = 2
        data[0].data[:2] = [11, 22]
        return self.fail

    def VCI_ReadErrInfo(self, *a):
        return 0

    def VCI_CloseDevice(self, *a):
        self.closes += 1
        return 1


@pytest.mark.parametrize("fail", ["open", "info", "init", "start", 0, 512, 0xFFFFFFFF])
def test_vci(monkeypatch, fail):
    assert (c.sizeof(hw.Board), c.sizeof(hw.Init), c.sizeof(hw.Packet)) == (80, 16, 24)
    assert hw.Packet.data.offset == 13 and hw.Board.reserved.offset == 72
    sdk = FakeSdk(fail)
    monkeypatch.setattr(hw, "load_sdk", lambda: sdk)
    z = hw.ZlgCanSource()
    if isinstance(fail, str):
        with pytest.raises(OSError):
            z.open(1, "listen", 0)
    else:
        z.open(1, "listen", 0)
        if fail > 512:
            with pytest.raises(OSError):
                z.receive(1)
        else:
            batch = z.receive(1)
            assert len(batch) == fail
            if batch:
                z.buffer[0].data[0] = 0
                assert batch[0].data == bytes([11, 22])
    z.close()
    z.close()
    assert sdk.closes == (fail != "open")


def test_shared_lifecycle(session, tmp_path):
    r = session.start_record(tmp_path / "new", 0.12)
    until(lambda: session.rec.state == "Recording")
    with pytest.raises(MonitorError):
        session.disconnect()
    with pytest.raises(MonitorError):
        session.start_record(tmp_path / "second")
    with pytest.raises(MonitorError):
        session.stop_record("stale")
    until(lambda: not session.record_active())
    info = session.stop_record(r["record_id"])
    assert info["complete"] and not info["empty"]
    path = tmp_path / "new/capture.sqlite"
    with Capture(path) as cap:
        frames = list(cap.read_frames())
        assert all(f.data == f.seq.to_bytes(8, "little") for f in frames)
        assert len(frames) == info["committed_frames"]
        assert cap.analyze()["record_complete"]
        cap.export_csv(tmp_path / "export")
        assert (tmp_path / "export/can_140.csv").exists()
    replay = ReplaySource()
    replay.open(path)
    replay.receive(replay.duration)
    assert replay.monitor.seq == frames[-1].seq
    replay.seek(0)
    assert replay.monitor.seq < frames[-1].seq
    replay.close()


def test_unplug(session, tmp_path):
    session.start_record(tmp_path / "r")
    until(lambda: session.rec.state == "Recording")
    session.source.fail = True
    until(lambda: session.done.is_set() and not session.record_active())
    assert not session.rec.status()["complete"]
    assert session.status()["state"] == "Error"
    with Capture(tmp_path / "r/capture.sqlite") as cap:
        assert not cap.analyze()["record_complete"]


def test_empty(session, tmp_path):
    session.source.silent = True
    time.sleep(0.03)
    session.start_record(tmp_path / "empty", 0.03)
    until(lambda: not session.record_active())
    assert session.rec.status()["empty"]
    assert session.rec.status()["complete"]
    with pytest.raises(MonitorError):
        session.start_record(tmp_path / "empty")


def test_isolation(session, tmp_path):
    session.queue.capacity = 0
    session.start_record(tmp_path / "queue", 0.12)
    until(lambda: not session.record_active())
    assert session.queue.lost > 0
    assert session.rec.committed > 0 and session.rec.status()["complete"]
    session.queue.capacity = 256
    session.start_record(tmp_path / "fail")
    session.rec.queue.capacity = 0
    until(lambda: not session.record_active())
    assert not session.rec.status()["complete"]
    seq = session.monitor.seq
    until(lambda: session.monitor.seq > seq)


def test_io_failure(session, tmp_path, monkeypatch):
    real = sqlite3.connect

    class Fail(sqlite3.Connection):
        def executemany(self, sql, *args):
            if "INTO frames" in sql:
                raise sqlite3.OperationalError("磁盘写入失败")
            return super().executemany(sql, *args)

    monkeypatch.setattr(sqlite3, "connect", lambda name: real(name, factory=Fail))
    session.start_record(tmp_path / "full")
    until(lambda: not session.record_active())
    assert session.rec.error == "磁盘写入失败"
    assert session.state == "Monitoring"
    with real(tmp_path / "full/capture.sqlite") as db:
        assert json.loads(db.execute("SELECT metadata FROM session").fetchone()[0])["complete"] is False


def test_conflict(server, session, tmp_path):
    def dispatch(i):
        return server.dispatch(
            {
                "request_id": str(i),
                "version": 1,
                "service_id": server.id,
                "method": "record.start",
                "params": {"session": session.id, "output": str(tmp_path / str(i))},
            }
        )

    with ThreadPoolExecutor(2) as pool:
        answers = list(pool.map(dispatch, [1, 2]))
    assert sum(x["ok"] for x in answers) == 1
    ok = next(i for i, a in enumerate(answers, 1) if a["ok"])
    assert dispatch(ok) == answers[ok - 1]
    assert server.query(session, "request.status", id=str(ok)) == answers[ok - 1]
    assert server.query(session, "request.status", id=str(3 - ok))["code"] == 8
    for method in ("transmit", "reset", "shutdown"):
        assert not server.dispatch({"request_id": "bad", "version": 1, "method": method, "params": {}})[
            "ok"
        ]
    with pytest.raises(MonitorError):
        server.manage("disconnect", session="old")
    session.stop_record(session.rec.id)
    until(lambda: not session.record_active())


def test_segment_and_pages(profile):
    m = Monitor(profile)
    m.update([sample(i, i, 1) for i in range(1, 601)])
    page = m.read_since("frames", now=600_000_000, seconds=0.6)
    assert len(page["rows"]) == 512
    assert page["rows"][0]["decoded"]["Ramp"] == (-1, "Valid")
    m.update([sample(601, 601, 1)])
    more = m.read_since(
        "frames",
        now=page["as_of_ns"],
        seconds=0.6,
        after_seq=page["next_after_seq"],
        through_seq=page["through_seq"],
    )
    assert len(more["rows"]) == 88 and more["rows"][-1]["seq"] == 600
    m.update([sample(603, 603, 3)])
    assert m.statistics()["intervals"]["STD:140"]["segments"] == 2
