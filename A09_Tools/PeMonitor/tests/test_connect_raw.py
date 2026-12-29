"""服务与 GUI 共用给定配置，控制器调用由替身截获。"""

import json
import sys
import time

import pytest
from conftest import Synthetic, until
from pe_monitor import cli
from pe_monitor.api import Capture, MonitorClient
from pe_monitor.config import MonitorError
from pe_monitor.hardware import zlg_vci
from pe_monitor.protocol import describe
from pe_monitor.service.server import MANAGE
from test_core import FakeSdk


class Loopback:
    def __init__(self, server):
        self.server = server

    def start(self):
        return self.query("hello")

    def query(self, method, **p):
        if method in MANAGE:
            return self.server.manage(method, **p)
        return self.server.query(self.server.session, method, **p)


@pytest.fixture
def local(server, tmp_path, monkeypatch):
    monkeypatch.setenv("PE_MONITOR_CONFIG", str(tmp_path / "default.toml"))
    monkeypatch.setattr(cli, "Client", lambda: Loopback(server))
    return Loopback(server)


def run(*args):
    return cli.run(cli.parser().parse_args(args))


def test_timing(monkeypatch):
    reference = {
        1000: "0014",
        800: "0016",
        500: "001c",
        400: "80fa",
        250: "011c",
        200: "81fa",
        125: "031c",
        100: "041c",
        50: "091c",
    }
    assert len(zlg_vci.BIT_TIMING) == len(reference)
    calls = []

    class Timing(FakeSdk):
        def VCI_InitCAN(self, d, i, ch, p):
            calls.append(bytes(p._obj)[12:])
            return 1

    sdk = Timing(0)
    monkeypatch.setattr(zlg_vci, "load_sdk", lambda: sdk)
    for k, expected in reference.items():
        src = zlg_vci.ZlgCanSource()
        assert src.open(0, "listen", 0, k * 1000)["bitrate"] == k * 1000
        assert calls[-1] == bytes.fromhex("01" + expected + "01")
        src.close()
    assert sdk.closes == 9


CONNECT = ("connect", "--channel", "0", "--mode", "listen")


def test_connect_modes(local, server, tmp_path):
    before = Synthetic.opens
    for invalid in ("500.0K", "-1", "12", "1Mbps", "500_000", "0", "nan"):
        with pytest.raises(MonitorError, match="波特率"):
            run(*CONNECT, "--bitrate", invalid)
    with pytest.raises(MonitorError):
        run(*CONNECT, "--profile", "bad")
    for args in [("connect",), (*CONNECT, "--profile", "demo", "--raw")]:
        with pytest.raises(SystemExit):
            run(*args)
    assert Synthetic.opens == before
    state = run(*CONNECT)
    assert state["bitrate"] == 1000000 and state["raw"]
    config = tmp_path / "default.toml"
    config.write_text("default_bitrate = 250000")
    assert local.query("status")["bitrate"] == 1000000
    with pytest.raises(MonitorError) as exc:
        run(*CONNECT, "--bitrate", "500k")
    assert exc.value.code == 8 and Synthetic.opens == before + 1
    run("disconnect", "--session", state["session_id"])
    with pytest.raises(MonitorError) as exc:
        local.query("connect", channel=0, mode="listen", expected_default=1000000)
    assert exc.value.code == 8 and not server.session
    for value, want in [
        (None, 250000),
        ("500k", 500000),
        ("500000", 500000),
        ("500K", 500000),
        ("1M", 1000000),
    ]:
        opts = ("--bitrate", value) if value else ()
        state = run(*CONNECT, "--raw", *opts)
        assert state["bitrate"] == want
        run("disconnect", "--session", state["session_id"])
    assert config.read_text() == "default_bitrate = 250000"
    config.write_text("default_bitrate = 123")
    with pytest.raises(MonitorError):
        run(*CONNECT)
    state = run(*CONNECT, "--profile", "demo", "--bitrate", "1m")
    assert not state["raw"]


def test_old_server(monkeypatch):
    class Old:
        def query(self, op):
            assert op == "hello"
            return {"instance": "legacy"}

    monkeypatch.setattr(cli, "Client", Old)
    with pytest.raises(MonitorError) as error:
        run(*CONNECT)
    assert error.value.code == 7


def test_gui_raw_attach(local, qtbot, tmp_path, server):
    from pe_monitor.gui.main_window import MainWindow
    from PySide6 import QtCore as C

    before = Synthetic.opens
    config = tmp_path / "default.toml"
    config.write_text("default_bitrate = 250000")
    w = MainWindow(
        client=local, settings=C.QSettings(str(tmp_path / "example.ini"), C.QSettings.IniFormat)
    )
    qtbot.addWidget(w)
    w.show()
    qtbot.waitUntil(lambda: w.bitrate.count() == 10)
    assert w.profile.currentIndex() == 0 and w.bitrate.currentData() == 250000
    w.bitrate.setCurrentIndex(w.bitrate.findData(500000))
    w.channel.setCurrentIndex(1)
    w.mode.setCurrentIndex(1)
    w.connect_device()
    qtbot.waitUntil(lambda: bool(w.sid and w.scope.raw_id.count()))
    s = server.session
    assert not w.bitrate.isEnabled() and s.info["bitrate"] == 500000
    s.start_record(tmp_path / "log")
    until(lambda: s.rec.state == "Recording")
    w.tabs.setCurrentIndex(1)
    w.scope.freeze.setChecked(True)
    with MonitorClient.attach(w.sid, client=local) as source:
        until(lambda: s.monitor.seq > 8)
        rows = list(source.iter_frames(from_seq=1, to_seq=8))
        assert [int.from_bytes(x.data, "little") for x in rows] == list(range(1, 9))
        assert source.inspect(320, duration=0.06)["counts"]["matched"] > 0
        assert (
            run(
                "frames",
                "--session",
                w.sid,
                "--id",
                "0x140",
                "--from-seq",
                "1",
                "--to-seq",
                "8",
                "--raw",
            )["rows"][-1]["seq"]
            == 8
        )
    assert s.rec.state == "Recording" and Synthetic.opens == before + 1
    w.close()
    w.pool.shutdown(wait=True)
    assert s.rec.state == "Recording"
    run("record", "stop", "--record", s.rec.id, "--session", s.id)
    until(lambda: not s.record_active())
    with Capture(tmp_path / "log/capture.sqlite") as cap:
        assert cap.info["bitrate"] == 500000
        cap.export_csv(tmp_path / "export")
        assert json.loads((tmp_path / "export/metadata.json").read_text())["bitrate"] == 500000


def test_scope_raw(qtbot):
    import numpy as np
    from pe_monitor.gui.scope import Scope

    scope = Scope()
    qtbot.addWidget(scope)
    scope.configure(describe(None))
    box, line = scope.panels[0][1][0]
    box.setCurrentIndex(box.findData("B0.1"))
    rows = [
        {
            "seq": i,
            "ns": i * 1000000,
            "remote": False,
            "extended": False,
            "can_id": 44,
            "decode_status": "not_requested",
            "data": d,
            "segment": seg,
        }
        for i, (d, seg) in enumerate([("01", 0), ("02", 0), ("", 0), ("03", 1)], 1)
    ]
    scope.append_raw({"rows": rows})
    scope.render()
    assert (
        list(line.yData[:2]) == [0, 1] and line.yData[-1] == 1 and np.isnan(line.yData[2:-1]).any()
    )
    box.setCurrentIndex(box.findData("B0"))
    scope.render()
    assert list(line.yData[:2]) == [1, 2]


def test_close_from_gui(local, qtbot, tmp_path, server, monkeypatch, capsys):
    from pe_monitor.gui.main_window import MainWindow
    from PySide6 import QtCore as C
    from PySide6 import QtWidgets as W

    state = run(*CONNECT)
    sid = state["session_id"]

    def fail():
        raise OSError("模拟关闭失败")

    server.session.source.close = fail
    w = MainWindow(
        client=local, settings=C.QSettings(str(tmp_path / "fail.ini"), C.QSettings.IniFormat)
    )
    qtbot.addWidget(w)
    w.show()
    qtbot.waitUntil(lambda: w.sid == sid)
    monkeypatch.setattr(W.QMessageBox, "question", lambda *a: W.QMessageBox.Yes)
    w.disconnect_device()
    qtbot.waitUntil(lambda: w.last_status.get("state") == "Error")
    assert w.last_status["session_id"] == sid and "关闭失败" in w.last_status["error"]
    monkeypatch.setattr(sys, "argv", ["pe-monitor", "disconnect", "--session", sid, "--json"])
    assert cli.main() == 3
    assert json.loads(capsys.readouterr().err)["code"] == 3
    assert local.query("status")["state"] == "Error"
    w.close()
    w.pool.shutdown(wait=True)
    server.session = None


def test_monitor_new_only(local, server, monkeypatch, capsys):
    sid = run(*CONNECT)["session_id"]
    until(lambda: server.session.monitor.seq > 0)
    server.session.source.silent = True
    time.sleep(0.03)
    monkeypatch.setattr(
        sys, "argv", ["pe-monitor", "monitor", "--session", sid, "--duration", ".05", "--jsonl"]
    )
    assert cli.main() == 4
    assert json.loads(capsys.readouterr().out.splitlines()[-1])["terminal"]
    server.session.source.silent = False
    assert cli.main() == 0
    assert json.loads(capsys.readouterr().out.splitlines()[-1])["seen"]
