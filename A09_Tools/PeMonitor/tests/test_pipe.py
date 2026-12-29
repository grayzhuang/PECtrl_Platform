"""需使用当前登录令牌运行，不向沙箱用户放宽 ACL。"""

import json
import os
import subprocess
import sys
import threading
import uuid
from concurrent.futures import ThreadPoolExecutor

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("PE_TEST_PIPE") != "1", reason="需在正常 Windows 登录会话设置 PE_TEST_PIPE=1"
)


def test_concurrent(server, tmp_path):
    import pywintypes
    import win32file
    from pe_monitor.client import Client
    from pe_monitor.config import MonitorError
    from pe_monitor.service.ipc import endpoint, identity, listen, permissions, request

    acl = permissions().SECURITY_DESCRIPTOR.GetSecurityDescriptorDacl()
    assert acl.GetAceCount() == 1 and acl.GetAce(0)[2] == identity()
    name = endpoint() + "-" + uuid.uuid4().hex
    ready = threading.Event()
    t = threading.Thread(target=listen, args=(server, name, ready), daemon=True)
    t.start()
    assert ready.wait(3)
    with pytest.raises(pywintypes.error):
        listen(server, name)
    owner = Client(name)
    hello = owner.query("hello")
    assert hello["session"] is None
    sid = owner.query("connect", profile="demo", channel=0, index=0, mode="listen")["session_id"]
    # 保持一个未交付消息体的慢端，另一进程仍需能查状态。
    slow = win32file.CreateFile(name, 3, 0, None, 3, 0, None)
    try:
        p = subprocess.run(
            [
                sys.executable,
                "-c",
                "import sys,json;from pe_monitor.client import Client;print(json.dumps(Client(sys.argv[1]).query('status')))",
                name,
            ],
            capture_output=True,
            timeout=6,
            check=True,
        )
        assert json.loads(p.stdout)["session_id"] == sid
    finally:
        slow.Close()
    with ThreadPoolExecutor(2) as pool:
        states = list(pool.map(lambda _: Client(name).query("status"), range(20)))
    assert all(s["session_id"] == sid for s in states)
    bad = request({"version": 7, "request_id": "1", "method": "reset", "params": {}}, name)
    assert not bad["ok"] and bad["code"] == 7
    with pytest.raises(MonitorError):
        owner.query("transmit")
    other = Client(name)
    other.query("hello")
    r = owner.query("record.start", session=sid, output=str(tmp_path / "capture"))
    with pytest.raises(MonitorError):
        other.query("disconnect", session=sid)
    other.query("record.stop", session=sid, record_id=r["record_id"])
    server.session.rec.thread.join(2)
    other.query("disconnect", session=sid)
    new = other.query("connect", profile="demo", channel=0, index=0, mode="listen")["session_id"]
    with pytest.raises(MonitorError):
        owner.query("disconnect", session=sid)
    assert owner.query("status")["session_id"] == new != sid
    other.query("disconnect", session=new)
    owner.query("shutdown")
    t.join(2)
    assert not t.is_alive()


def test_busy_before_write_only(monkeypatch):
    """等待空闲后另一个客户端可能先接入。只在写入前等待，禁止重发。"""
    from pe_monitor.config import MonitorError
    from pe_monitor.service import ipc

    handles = []
    waits = []
    sent = []

    class Handle:
        def Close(self):
            handles.append("closed")

    def open_pipe(*args):
        handles.append("open")
        if len(handles) < 3:
            raise ipc.pywintypes.error(231, "CreateFile", "busy")
        return Handle()

    def fail_read(handle):
        raise ipc.pywintypes.error(231, "ReadFile", "busy")

    monkeypatch.setattr(ipc.win32file, "CreateFile", open_pipe)
    monkeypatch.setattr(ipc.win32pipe, "WaitNamedPipe", lambda name, ms: waits.append(ms))
    monkeypatch.setattr(ipc, "write", lambda handle, obj: sent.append(obj))
    monkeypatch.setattr(ipc, "read", fail_read)
    command = {"request_id": "once", "method": "disconnect"}
    with pytest.raises(MonitorError) as exc:
        ipc.request(command, "unused")
    assert exc.value.code == 7
    assert sent == [command] and handles == ["open", "open", "open", "closed"]
    assert len(waits) == 2 and 0 < waits[1] <= waits[0] <= 1000


def test_pipe_wait_budget(monkeypatch):
    from pe_monitor.config import MonitorError
    from pe_monitor.service import ipc

    def busy(*args):
        raise ipc.pywintypes.error(231, "CreateFile", "busy")

    class Clock:
        monotonic = staticmethod(iter([0, 0.25, 0.75, 1.0]).__next__)

    waits = []
    monkeypatch.setattr(ipc, "time", Clock)
    monkeypatch.setattr(ipc.win32file, "CreateFile", busy)
    monkeypatch.setattr(ipc.win32pipe, "WaitNamedPipe", lambda name, ms: waits.append(ms))
    with pytest.raises(MonitorError) as exc:
        ipc.request({"request_id": "deadline"}, "unused")
    assert exc.value.code == 7 and waits == [750, 250]
