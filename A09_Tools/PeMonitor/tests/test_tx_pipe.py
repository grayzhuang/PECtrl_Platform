"""跨进程回归。每例独立随机后缀，不使用常规服务地址。"""

import json
import os
import runpy
import subprocess
import sys
import threading
import uuid
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path

import pytest
from conftest import until
from test_tx_session import CONNECT, ECHO, EXAMPLES, Node
from pe_monitor.client import Client
from pe_monitor.service import ipc
from pe_monitor.service.server import Server
from pe_monitor.tx import verify_tx

pytestmark = pytest.mark.skipif(
    os.getenv("PE_TEST_PIPE") != "1", reason="需要当前 Windows 登录令牌"
)


@contextmanager
def isolated():
    name = ipc.endpoint() + "-tx-sim-" + uuid.uuid4().hex
    node = Node()
    server = Server(lambda: node, action=ECHO)
    ready = threading.Event()
    thread = threading.Thread(target=ipc.listen, args=(server, name, ready), daemon=True)
    thread.start()
    assert ready.wait(4)
    c = Client(name)
    c.query("hello")
    try:
        yield name, c, node, server
    finally:
        if server.session:
            s = server.session
            s.stop.set()
            s.rx.join(4)
            s.process.join(4)
            if s.rec:
                s.rec.thread.join(4)
        server.stopping = True
        thread.join(2)


def test_cli_race(tmp_path):
    cli = runpy.run_path(str(EXAMPLES / "tx_smoke.py"))["cli"]
    with isolated() as (name, c, node, srv):
        sid = c.query("connect", **CONNECT)["session_id"]

        def compete(i):
            return cli(
                name,
                "tx",
                "run",
                "--session",
                sid,
                "--slot",
                "1",
                "--digest",
                ECHO.digest,
                "--output",
                tmp_path / str(i),
            )

        with ThreadPoolExecutor(2) as pool:
            reports = list(pool.map(compete, range(2)))
        assert sorted(x["exit_code"] for x in reports) == [0, 8], reports
        assert len(node.calls) == 1
        assert len(list(tmp_path.glob("*/record/capture.sqlite"))) == 1
        success = next(r for r in reports if r["exit_code"] == 0)
        task = cli(name, "tx", "status", "--session", sid, "--slot", 1)["task"]
        assert task["task_id"] == success["task_id"] and task["stage"] == "DONE"
        assert "ticket" not in str(reports)


@pytest.mark.parametrize("commit", [False, True])
def test_client_exit(tmp_path, commit):
    code = r"""
import os,sys,time
from pe_monitor.client import Client
name,sid,digest,out,commit=sys.argv[1:]
assert name and "-tx-sim-" in name
c=Client(name)
key=dict(session=sid,slot=1)
c.query("hello")
prep=c.query("tx.prepare",**key,digest=digest,output=out)
if commit=="yes":
    while c.query("tx.status",**key)["stage"]!="READY":
        time.sleep(0.005)
    c.query("tx.commit",**key,task=prep["task_id"],ticket=prep["ticket"])
os._exit(23)
"""
    with isolated() as (name, c, node, srv):
        sid = c.query("connect", **CONNECT)["session_id"]
        child = subprocess.run(
            [
                sys.executable,
                "-c",
                code,
                name,
                sid,
                ECHO.digest,
                str(tmp_path),
                "yes" if commit else "no",
            ],
            capture_output=True,
            timeout=5,
        )
        assert child.returncode == 23, child.stderr
        until(lambda: c.query("tx.status", session=sid, slot=1)["stage"] == "DONE")
        assert len(node.calls) == int(commit)
        assert verify_tx(tmp_path)["exit_code"] == (0 if commit else 8)


@pytest.mark.skipif(not os.getenv("PE_TEST_V03_SRC"), reason="未指定 V0.3 安装目录")
def test_previous_cli_and_gui(tmp_path):
    """同一合成会话分别附加旧 CLI 和旧 GUI。禁止启动后备服务。"""
    env = dict(
        os.environ,
        PYTHONPATH=str(Path(os.environ["PE_TEST_V03_SRC"]).resolve(strict=True)),
        QT_QPA_PLATFORM="offscreen",
    )
    bootstrap = r"""
import sys,time,subprocess
from pe_monitor import __version__
from pe_monitor.service import ipc
assert __version__=="0.3.0"
name=sys.argv.pop(1)
assert name.startswith(ipc.endpoint()+"-tx-sim-")
ipc.endpoint=lambda:name
def no_launch(*a,**kw):
    raise AssertionError("不允许启动服务")
subprocess.Popen=no_launch
"""
    gui = r"""
from pe_monitor.client import Client
from pe_monitor.gui.main_window import MainWindow,W,C
sid,ini=sys.argv[1:]
app=W.QApplication([])
w=MainWindow(client=Client(name),settings=C.QSettings(ini,C.QSettings.IniFormat))
w.show()
w.tabs.setCurrentIndex(1)
try:
    start=time.monotonic()
    while not (w.sid==sid and w.feed.cursor and w.scope.series):
        app.processEvents()
        time.sleep(.01)
        assert time.monotonic()-start<10
    print(w.sid,w.feed.cursor)
finally:
    w.close()
"""
    with isolated() as (name, c, node, srv):
        sid = c.query("connect", mode="listen", channel=0, bitrate=500000, index=0)["session_id"]

        def child(code, *args):
            return subprocess.run(
                [sys.executable, "-c", bootstrap + code, name, *args],
                capture_output=True,
                timeout=18,
                env=env,
                check=True,
            ).stdout

        status = json.loads(
            child("\nfrom pe_monitor.cli import main\nraise SystemExit(main())", "status", "--json")
        )
        assert status["session_id"] == sid and status["tx"] is None
        assert sid.encode() in child(gui, sid, str(tmp_path / "old.ini"))
        assert c.query("status")["session_id"] == sid and not node.calls
