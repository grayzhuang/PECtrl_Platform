"""V0.2 原始路径、文件完整性与连接边界。"""

import json
import sqlite3
import sys
import time

import pytest
from conftest import until
from pe_monitor import cli
from pe_monitor.api import MonitorClient
from pe_monitor.config import MonitorError
from pe_monitor.core.monitor import Monitor
from pe_monitor.protocol import Frame
from pe_monitor.storage.reader import Capture


def test_close_failure(server, session):
    def fail():
        raise OSError("关闭失败")

    session.source.close = fail
    with pytest.raises(MonitorError) as exc:
        server.manage("disconnect", session=session.id)
    assert exc.value.code == 3 and server.session is session
    assert session.status()["state"] == "Error"
    with pytest.raises(MonitorError):
        server.manage("connect", channel=0, mode="normal")
    server.session = None


def test_export_gap(session, tmp_path):
    session.start_record(tmp_path / "rec", 0.12)
    until(lambda: not session.record_active())
    path = tmp_path / "rec/capture.sqlite"
    with sqlite3.connect(path) as db:
        seq = db.execute("select min(seq)+1 from frames").fetchone()[0]
        db.execute("delete from frames where seq=?", (seq,))
    with Capture(path) as c:
        assert not c.analyze()["record_complete"]
        result = c.export_csv(tmp_path / "out", 0, 0.01)
        assert not result["record_complete"]
        assert result["first_gap"] == seq
        assert "记录结束" not in (tmp_path / "out/events.csv").read_text("utf-8-sig")


def test_missing_fault_does_not_stop_record(server, tmp_path, profile):
    original = server.source

    class FaultSource(original):
        def receive(self, first):
            time.sleep(0.002)
            if not server.session.rec or server.session.rec.state != "Recording" or first > 3:
                return ()
            word = (7, 65535, 0)[first - 1]
            data = bytes(6) + word.to_bytes(2, "little")
            return (Frame(first, time.monotonic_ns(), 0, 320, data, 8),)

    cfg = tmp_path / "case.toml"
    cfg.write_text(profile.text + "\n[missing]\nFault = 65535\n", encoding="utf-8")
    (tmp_path / "demo.dbc").write_bytes(profile.dbc)
    server.source = FaultSource
    server.profiles = lambda alias: cfg
    server.manage("connect", channel=0, mode="listen", profile="case")
    s = server.session
    s.start_record(tmp_path / "rec", 0.12)
    until(lambda: not s.record_active())
    assert s.state == "Monitoring" and s.error is None
    assert s.rec.status()["complete"] and s.rec.committed == 3
    page = s.monitor.read_since("frames", by_seq=True)
    assert [row["decoded"]["Fault"] for row in page["rows"]] == [
        (7, "Valid"), (None, "NotAvailable"), (0, "Valid")
    ]
    assert [e[0] for e in s.monitor.events if "故障字" in e[2]] == [1, 3]
    with Capture(tmp_path / "rec/capture.sqlite") as cap:
        assert cap.analyze()["decode_counts"] == {"decoded": 3}


@pytest.mark.parametrize("n", [0, 1])
def test_duration_device_failure(monkeypatch, capsys, n):
    class Failed:
        def __init__(self):
            self.monitor = Monitor(None)
            self.failed = False

        def query(self, op, **opts):
            if op == "hello":
                return {"capabilities": {"raw": True}}
            assert opts.pop("session") == "test"
            if op == "status":
                return dict(self.monitor.snapshot(), state="Error" if self.failed else "Monitoring",
                            error="模拟拔出" if self.failed else None)
            assert op == "frames"
            if not self.failed and n:
                self.monitor.update([Frame(1, 1, 0, 320, bytes(8), 8)])
            self.failed = True
            return self.monitor.read_since("frames", **opts)

    c = Failed()
    monkeypatch.setattr(cli, "Client", lambda: c)
    monkeypatch.setattr(sys, "argv", [
        "pe-monitor", "inspect", "--session", "test", "--duration", "0.01", "--json"
    ])
    assert cli.main() == 3
    result = json.loads(capsys.readouterr().out)
    assert result["reason"] == "DEVICE_ERROR" and result["counts"]["matched"] == n
    assert result["window"]["error"] == "模拟拔出"
    with MonitorClient.attach("test", client=c) as source:
        with pytest.raises(MonitorError) as exc:
            source.discover(duration=1)
        assert exc.value.code == 3
        if n:
            assert source.frames(from_seq=1, to_seq=1)["rows"][0]["seq"] == 1
