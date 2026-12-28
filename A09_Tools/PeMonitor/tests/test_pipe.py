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
