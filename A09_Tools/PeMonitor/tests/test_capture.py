"""管理超时、替换和提前结束均用本地合成服务。"""

import json
import sys

import pytest
from conftest import until
from pe_monitor import cli
from pe_monitor.capture import capture_record
from pe_monitor.client import Client
from pe_monitor.config import MonitorError


@pytest.fixture
def local(monkeypatch, server, session):
    from pe_monitor.service import ipc

    writes = []

    def send(request, name):
        if request["method"].startswith("record."):
            writes.append(request["method"])
        return server.dispatch(request)

    monkeypatch.setattr(ipc, "request", send)
    return session, writes


def test_empty_capture(tmp_path, local):
    s, actions = local
    s.source.silent = True
    out = tmp_path / "empty"
    r = capture_record(Client(), s.id, out, 0.04)
    assert r["empty"] and r["exit_code"] == 0 and r["record_complete"]
    with pytest.raises(MonitorError) as ex:
        capture_record(Client(), s.id, out, 0.02)
    assert ex.value.code == 5 and actions.count("record.start") == 1


def test_early_stop(tmp_path, local, monkeypatch):
    s, actions = local
    c = Client()
    query = c.query

    def stop(method, **kwargs):
        r = query(method, **kwargs)
        if method == "record.start":
            s.stop_record(r["record_id"])
        return r

    monkeypatch.setattr(c, "query", stop)
    r = capture_record(c, s.id, tmp_path / "early", 30)
    assert r["exit_code"] == 10 and r["record_complete"]
    assert r["elapsed_ns"] < r["requested_ns"]


def test_pending(tmp_path, local, monkeypatch, capsys):
    s, actions = local
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "pe-monitor",
            "capture",
            "--session",
            s.id,
            "--output",
            str(tmp_path / "a"),
            "--duration",
            "2",
            "--timeout",
            "0.01",
            "--json",
        ],
    )
    assert cli.main() == 7
    data = json.loads(capsys.readouterr().out)
    assert data["record_id"] == s.rec.id and data["unconfirmed"] and s.record_active()
    with pytest.raises(MonitorError) as ex:
        capture_record(Client(), s.id, tmp_path / "second", 0.1)
    assert ex.value.code == 8 and "record.stop" not in actions


def test_lost_reply(local, tmp_path, monkeypatch):
    from pe_monitor.service import ipc

    s, actions = local
    send = ipc.request

    def lost(r, n):
        result = send(r, n)
        if r["method"] == "record.start":
            raise MonitorError("回执丢失", 7)
        return result

    monkeypatch.setattr(ipc, "request", lost)
    client = Client()
    with pytest.raises(MonitorError) as ex:
        capture_record(client, s.id, tmp_path / "lost", 0.3)
    info = ex.value.details
    original = client.query("request.status", id=info["request_id"])
    assert info["unconfirmed"] and original["result"]["record_id"] == s.rec.id
    assert actions == ["record.start"]


@pytest.mark.parametrize("device_error", [False, True])
def test_replaced(local, tmp_path, monkeypatch, device_error):
    s, actions = local
    c = Client()
    query = c.query

    def swap(method, **kw):
        if method == "record.status" and actions == ["record.start"]:
            until(lambda: not s.record_active())
            query("record.start", session=s.id, output=str(tmp_path / "second"), duration=1)
        result = query(method, **kw)
        if device_error and method == "status" and actions.count("record.start") == 2:
            return dict(result, state="Error", error="后续任务设备异常")
        return result

    monkeypatch.setattr(c, "query", swap)
    if device_error:
        with pytest.raises(MonitorError) as e:
            capture_record(c, s.id, tmp_path / "first", 0.04)
        assert e.value.code == 3
        r = e.value.details
        assert r["record_complete"] and r["record_state"] == "Complete"
    else:
        r = capture_record(c, s.id, tmp_path / "first", 0.04)
        assert r["exit_code"] == 0
    assert r["record_id"] != s.rec.id
    assert s.record_active() and "record.stop" not in actions


def test_device_error_without_readable_file(local, tmp_path, monkeypatch):
    from pe_monitor.storage.reader import Capture

    s, actions = local
    c = Client()
    query = c.query

    def fail_after_start(method, **kw):
        result = query(method, **kw)
        if method == "status" and "record.start" in actions:
            return dict(result, state="Error", error="接收中断")
        return result

    def unreadable(*args, **kwargs):
        raise OSError("无法读库")

    monkeypatch.setattr(c, "query", fail_after_start)
    monkeypatch.setattr(Capture, "open", unreadable)
    with pytest.raises(MonitorError) as e:
        capture_record(c, s.id, tmp_path / "no-read", 0.04)
    assert e.value.code == 3 and e.value.details["record_complete"] is None
    assert e.value.details["record_error"] == "无法读库"


def test_cancel(local, tmp_path, monkeypatch):
    s, actions = local
    c = Client()
    query = c.query

    def cancel(method, **kw):
        if method == "record.status":
            raise KeyboardInterrupt
        return query(method, **kw)

    monkeypatch.setattr(c, "query", cancel)
    with pytest.raises(MonitorError) as ex:
        capture_record(c, s.id, tmp_path / "cancel", 1)
    assert ex.value.code == 130 and ex.value.details["record_id"] == s.rec.id
    assert s.record_active() and "record.stop" not in actions


def test_capture_process_loss_and_overflow(tmp_path, local, monkeypatch):
    s, actions = local
    s.queue.capacity = 0
    r = capture_record(Client(), s.id, tmp_path / "complete", 0.1)
    assert s.queue.lost > 0 and r["record_complete"] and not r["empty"]
    until(lambda: not s.record_active())
    s.queue.capacity = 256
    c = Client()
    query = c.query

    def overflow(method, **kw):
        res = query(method, **kw)
        if method == "record.start":
            s.rec.queue.capacity = 0
        return res

    monkeypatch.setattr(c, "query", overflow)
    r = capture_record(c, s.id, tmp_path / "incomplete", 1)
    assert r["exit_code"] == 6 and not r["record_complete"]


def test_unknown_cached_result(local):
    s, actions = local
    with pytest.raises(MonitorError) as e:
        Client().query("request.status", id="not-retained")
    assert e.value.code == 4 and not actions
