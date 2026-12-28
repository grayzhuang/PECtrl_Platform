"""只用合成数据。Qt 设置重定向至临时目录。"""

import json
import subprocess
import sys

from conftest import until
from pe_monitor.gui.main_window import MainWindow
from pe_monitor.gui.scope import Scope
from pe_monitor.protocol import Frame
from pe_monitor.storage.recorder import Recorder
from PySide6 import QtCore as C


def test_view_freeze(qtbot, profile):
    view = Scope()
    qtbot.addWidget(view)
    view.configure(profile.describe())
    view.append(
        {"rows": [[1, 0, {"Ramp": 0}, 0], [2, 10000000, {"Ramp": 15}, 0], [3, 20000000, {"Ramp": 0}, 0]]}
    )
    view.render()
    curve = view.panels[0][1][0][1]
    assert max(curve.yData) == 15
    view.freeze.setChecked(True)
    view.append({"rows": [[4, 30000000, {"Ramp": 20}, 0]]})
    view.render()
    assert max(curve.yData) == 15
    view.freeze.setChecked(False)
    assert max(curve.yData) == 20
    view.cursor.setChecked(True)
    view.move_marker(0, 0.01)
    assert all(abs(p[0].value() - 0.01) < 1e-8 for p in view.markers)


def test_replay(qtbot, tmp_path, profile):
    r = Recorder(tmp_path / "capture", profile, {"source": "synthetic", "session_id": "S"})
    r.thread.start()
    r.ready.wait(2)
    r.begin(1, 0)
    r.queue.put(tuple(Frame(i, i * 10000000, 0, 320, i.to_bytes(8, "little"), 8) for i in range(1, 101)))
    r.finish(100)
    r.thread.join(2)
    path = r.path / "capture.sqlite"
    w = MainWindow(path, 5, settings=C.QSettings(str(tmp_path / "example.ini"), C.QSettings.IniFormat))
    qtbot.addWidget(w)
    w.show()
    qtbot.waitUntil(lambda: w.last_status.get("as_of_seq") == 100, timeout=5000)
    assert "合成" in w.banner.text()
    assert w.scope.meta["Ramp"]["unit"] == "A"
    w.enqueue("pause", True)
    qtbot.waitUntil(lambda: w.feed.paused)
    w.slider.setValue(500)
    w.seek()
    qtbot.waitUntil(lambda: w.last_status["as_of_seq"] == 50)
    w.close()
    w.pool.shutdown(wait=True)
    p = subprocess.run(
        [sys.executable, "-m", "pe_monitor", "analyze", str(path), "--json"],
        capture_output=True,
        check=True,
    )
    assert json.loads(p.stdout)["frames_saved"] == 100


def test_detach_keeps_recording(qtbot, session, tmp_path, server):
    class LocalClient:
        def start(self):
            return None

        def query(self, method, **p):
            assert method not in ("disconnect", "record.stop", "shutdown")
            return server.query(session, method, **p)

    session.start_record(tmp_path / "r")
    for i in range(2):
        w = MainWindow(
            client=LocalClient(), settings=C.QSettings(str(tmp_path / "test.ini"), C.QSettings.IniFormat)
        )
        qtbot.addWidget(w)
        w.show()
        qtbot.waitUntil(lambda win=w: win.sid == session.id and win.rid == session.rec.id)
        w.close()
        w.pool.shutdown(wait=True)
        assert session.rec.state == "Recording"
    session.stop_record(session.rec.id)
    until(lambda: not session.record_active())
    assert session.rec.status()["complete"]


def test_dialog_uses_original_target(qtbot, monkeypatch, tmp_path):
    from PySide6 import QtWidgets as W

    w = MainWindow(settings=C.QSettings(str(tmp_path / "ids.ini"), C.QSettings.IniFormat))
    qtbot.addWidget(w)
    w.timer.stop()

    def change(*args):
        w.sid = "new"
        w.rid = "next"
        return W.QMessageBox.Yes

    monkeypatch.setattr(W.QMessageBox, "question", change)
    w.sid = "original"
    w.disconnect_device()
    assert w.action == ("disconnect", {"session": "original"})
    w.action = None
    w.sid, w.rid = "original", "first"
    w.stop_record()
    assert w.action == ("record.stop", {"session": "original", "record_id": "first"})
    w.close()
