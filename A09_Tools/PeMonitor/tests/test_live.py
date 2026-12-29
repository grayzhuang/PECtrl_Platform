"""用可控状态和分页验证开始边界，不读取真实会话。"""

from types import SimpleNamespace

import pytest
from pe_monitor import api
from pe_monitor.api import MonitorClient
from pe_monitor.config import MonitorError
from pe_monitor.protocol import Frame


class Source:
    service_id = "one"

    def __init__(self):
        self.now = 1000000000
        self.after = 95
        self.n = 100
        self.vals = {}
        self.gap = None
        self.state = "Monitoring"
        self.pages = []

    def sleep(self, seconds):
        self.now += max(1, round(seconds * 1e9))
        self.after = self.n

    def query(self, method, **params):
        if method == "hello":
            return {"capabilities": {"raw": True}}
        if method == "status":
            return dict(
                state=self.state,
                received=100 if self.now == 1000000000 else self.n,
                as_of_seq=self.after,
                host_ns=self.now,
                session_id="s",
                channel=0,
                bitrate=500000,
                tick_ns=100000,
                process_queue={"lost": 0},
            )
        if method == "profile":
            return {"meta": {"A": {"expiry_ms": 50}}}
        assert method == "frames"
        start = params["after_seq"]
        end = min(self.after, params["through_seq"])
        last = min(start + 512, end)
        rows = []
        self.pages.append(start)
        for seq in range(start + 1, last + 1):
            ns, key, value = self.vals.get(seq, (1000000100, 225, None))
            d = Frame(seq, ns, 0, key, bytes(7), 7, timestamp=seq * 100, valid=True).json()
            rows.append(
                dict(d, decoded={"A": [value, "Valid" if value is not None else "Invalid"]})
            )
        return dict(
            rows=rows,
            gap=self.gap,
            truncated=False,
            through_seq=end,
            next_after_seq=last,
            as_of_ns=self.now,
            tick_ns=100000,
        )


@pytest.fixture
def live(monkeypatch):
    src = Source()
    monkeypatch.setattr(api, "time", SimpleNamespace(sleep=src.sleep, monotonic_ns=lambda: src.now))
    return MonitorClient.attach("s", client=src)


def test_new_deadline(live):
    s = live.client
    s.n = 613
    s.vals = {97: (999999999, 224, 1), 101: (1000000000, 224, 1), 613: (1010000000, 224, 1)}
    result = live.wait(timeout=0.01, can_id=224, frame="std-data")
    assert result["sample"]["seq"] == 613 and result["exit_code"] == 0
    assert s.pages == [100, 612]


@pytest.mark.parametrize("ts", [1000000000, 1010000001])
def test_no_match(live, ts):
    s = live.client
    s.n = 101
    s.vals[101] = (ts, 224, 1)
    assert live.wait(timeout=0.01, can_id=224, frame="std-data")["exit_code"] == 4


def test_signal(live):
    s = live.client
    s.n = 107
    s.vals = {
        i + 101: (1000000000 + t * 1000000, 224, v)
        for i, (t, v) in enumerate([(1, 3), (2, 3), (3, None), (4, 5), (54, 6), (55, 7), (56, 9)])
    }
    r = live.wait(timeout=0.1, signal="A", changed=True)
    assert r["sample"]["seq"] == 106
    with pytest.raises(MonitorError):
        live.wait(timeout=0.1, signal="B", changed=True)


def test_live_check(live):
    live.client.n = 103
    r = live.check(
        "period", duration="0.01", can_id=225, frame="std-data", expected_ms=10, tolerance_ms=0
    )
    assert r["counts"]["intervals"] == 2 and r["result"] == "PASS"


def test_live_gap(live):
    live.client.n = 103
    live.client.gap = [101, 102]
    r = live.wait(timeout=0.01, can_id=225, frame="std-data")
    assert r["exit_code"] == 10


def test_not_processed(live, monkeypatch):
    s = live.client
    s.n = 101
    monkeypatch.setattr(
        api.time, "sleep", lambda delay: setattr(s, "now", s.now + int(delay * 1e9) + 1000000)
    )
    r = live.wait(timeout=0.01, can_id=225, frame="std-data")
    assert r["exit_code"] == 10 and r["window"]["truncated"]


@pytest.mark.parametrize("state,code", [("Closing", 3), ("Error", 3), ("other", 8)])
def test_changed_source(live, state, code, monkeypatch):
    s = live.client
    original = s.sleep

    def interrupt(t):
        original(t)
        if state == "other":
            s.service_id = "other"
        else:
            s.state = state

    monkeypatch.setattr(api.time, "sleep", interrupt)
    with pytest.raises(MonitorError) as ex:
        live.check("presence", can_id=224, frame="std-data", duration=0.01)
    assert ex.value.code == code


def test_unmatched_target_and_stale(live):
    r = live.wait(timeout=0.02, can_id=225, frame="std-data")
    assert r["exit_code"] == 4 and r["window"]["first_seq"] is None
    with pytest.raises(MonitorError):
        live.wait(timeout=1, can_id=2048, frame="std-data")
