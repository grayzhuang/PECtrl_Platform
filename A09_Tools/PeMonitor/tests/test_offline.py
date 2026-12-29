import ast
import json
import subprocess
import sys
from pathlib import Path

from pe_monitor.hardware import zlg_vci
from pe_monitor.storage.reader import Capture


def test_doctor_without_profile(monkeypatch, tmp_path):
    from pe_monitor.config import doctor

    monkeypatch.setenv("PE_MONITOR_CONFIG", str(tmp_path / "absent.toml"))
    report = doctor()
    assert list(report["profiles"]) == ["demo"]
    assert "sdk_error" in report


def test_doctor_rejects_x86_before_loading(monkeypatch, tmp_path):
    from pe_monitor.config import doctor

    config = tmp_path / "profile.toml"
    config.write_text("sdk = '" + tmp_path.as_posix() + "'", encoding="utf-8")
    monkeypatch.setenv("PE_MONITOR_CONFIG", str(config))
    (tmp_path / "ControlCAN.dll").write_bytes(
        bytes(60) + (64).to_bytes(4, "little") + b"PE\x00\x00\x4c\x01"
    )
    assert "x64" in doctor()["sdk_error"]


def test_whitelist():
    root = Path(zlg_vci.__file__).parents[1]
    names = set()
    transmit_calls = []
    for source in root.rglob("*.py"):
        tree = ast.parse(source.read_text(encoding="utf-8"))
        parents = {
            child: parent for parent in ast.walk(tree) for child in ast.iter_child_nodes(parent)
        }
        for node in ast.walk(tree):
            word = node.attr if isinstance(node, ast.Attribute) else getattr(node, "value", None)
            if word == "VCI_Transmit":
                # 保留普通路径的七个符号。实验路径仅在设备适配器内绑定和调用。
                assert source == Path(zlg_vci.__file__) and isinstance(node, ast.Attribute)
                parent = parents[node]
                owner = parent
                while not isinstance(owner, ast.FunctionDef):
                    owner = parents[owner]
                if isinstance(parent, ast.Call):
                    transmit_calls.append(owner.name)
                else:
                    assert owner.name == "open" and isinstance(parent, ast.Attribute)
                    assert parent.attr in {"argtypes", "restype"}
                continue
            if isinstance(word, str) and word.startswith("VCI_") and word.isidentifier():
                names.add(word)
    assert transmit_calls == ["transmit_one"]
    assert names == {
        "VCI_OpenDevice",
        "VCI_CloseDevice",
        "VCI_ReadBoardInfo",
        "VCI_InitCAN",
        "VCI_StartCAN",
        "VCI_Receive",
        "VCI_ReadErrInfo",
    }


def test_process_exit(tmp_path):
    path = tmp_path / "run"
    p = subprocess.run(
        [
            sys.executable,
            "-c",
            """
import os,sys,time
from pe_monitor.storage.recorder import Recorder
from pe_monitor.config import DEMO
from pe_monitor.protocol import load_profile,Frame
r=Recorder(sys.argv[1],load_profile(DEMO),dict(source="synthetic"))
r.thread.start()
r.ready.wait()
r.begin(1,0)
r.queue.put((Frame(1,1,0,320,bytes(8),8),))
while not r.committed:
    time.sleep(.01)
os._exit(42)
""",
            str(path),
        ],
        timeout=8,
        check=False,
    )
    assert p.returncode == 42
    with Capture(path / "capture.sqlite") as cap:
        info = cap.analyze()
        assert not info["record_complete"] and info["frames_saved"] == 1
    out = subprocess.run(
        [sys.executable, "-m", "pe_monitor", "analyze", str(path / "capture.sqlite"), "--json"],
        capture_output=True,
        check=False,
    )
    assert out.returncode == 6 and not json.loads(out.stdout)["record_complete"]
