import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from pe_monitor.config import DEMO
from pe_monitor.protocol import Frame, load_profile
from pe_monitor.service.server import Server


def until(check, timeout=4):
    deadline = time.monotonic() + timeout
    while not check():
        assert time.monotonic() < deadline, "等待状态超时"
        time.sleep(0.005)


class Synthetic:
    opens = closes = 0

    def __init__(self):
        self.fail = False
        self.silent = False

    def open(self, **args):
        type(self).opens += 1
        return {"source": "synthetic"}

    def receive(self, first):
        time.sleep(0.003)
        if self.fail:
            raise OSError("模拟拔出")
        if self.silent:
            return ()
        return (Frame(first, time.monotonic_ns(), 0, 320, first.to_bytes(8, "little"), 8),)

    def close(self):
        type(self).closes += 1


@pytest.fixture
def profile():
    return load_profile(DEMO)


@pytest.fixture
def server():
    s = Server(Synthetic)
    yield s
    if s.session:
        session = s.session
        if session.record_active():
            session.stop_record(session.rec.id)
            session.rec.thread.join(3)
        session.disconnect()
    s.stopping = True


@pytest.fixture
def session(server):
    server.manage("connect", profile="demo", channel=0, mode="listen")
    return server.session
