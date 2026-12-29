"""独立手写的测试节点向量，主机时间为整数 ns。"""

import json
import sys
from pathlib import Path

import pytest
from pe_monitor.config import MonitorError
from pe_monitor.cli import main
from pe_monitor.service import ipc
from pe_monitor.hardware import zlg_vci
from pe_monitor.protocol import Frame
from pe_monitor.tx import load_action, build_request, match_response

EX = Path(__file__).resolve().parents[1] / "examples"
TAG = bytes.fromhex("11 22 33 44")
OK = bytes.fromhex("5A 81 11 22 33 44 00")


def test_action(tmp_path):
    spec = load_action(EX / "bench_echo.json")
    assert build_request(spec, TAG) == bytes.fromhex("A5 01 11 22 33 44")
    assert spec.tx_id == 1440 and spec.preview()["data"] == "A5 01 TT TT TT TT"
    fixed = load_action(EX / "bench_mark.json")
    assert build_request(fixed, b"") == bytes([170, 85]) and fixed.tx_id == 1442
    assert fixed.preview()["data"] == "AA 55"
    p = tmp_path / "bad.json"
    for key, value in [
        ("schema", True),
        ("request.id", 2048),
        ("request.id", False),
        ("kind", "script"),
        ("response.id", 1440),
        ("response.prefix", "01 02 03 04"),
        ("response.timeout_ms", 19),
        ("request.prefix", "A5 1"),
        ("request.data", "00"),
        ("device.bitrate", 1),
        ("x", 1),
    ]:
        obj = json.loads((EX / "bench_echo.json").read_text())
        a, sep, b = key.partition(".")
        if sep:
            obj[a][b] = value
        else:
            obj[a] = value
        p.write_text(json.dumps(obj))
        with pytest.raises(MonitorError):
            load_action(p)
    for text in ['{"schema":1,"schema":1}', " " * 4097, "null", '{"x":NaN}']:
        p.write_text(text)
        with pytest.raises(MonitorError):
            load_action(p)


def frame(n=42, t=215000000, data=OK, **opts):
    return Frame(n, t, 0, 1441, data, len(data), **opts)


def test_unrelated_counts():
    spec = load_action(EX / "bench_echo.json")
    rows = [
        frame(41)._replace(channel=1),
        frame(42)._replace(can_id=1442),
        frame(43, extended=True),
        frame(44, remote=True),
        frame(45, data=b"\x55"),
        frame(46, data=bytes.fromhex("5A 81 11 22 33 45 00")),
        frame(47),
    ]
    result = match_response(spec, TAG, rows, 40, 200000000, 203000000)
    assert result["counts"] == dict(
        scanned=7,
        other_channel=1,
        other_id=1,
        extended=1,
        remote=1,
        other_prefix=1,
        other_tag=1,
        malformed=0,
        matched=1,
    )
    assert result["rx"]["seq"] == 47 and result["exit_code"] == 0
    assert match_response(spec, TAG, rows, 40, 200000000, 300000001)["exit_code"] == 10
    assert (
        match_response(spec, TAG, [frame()._replace(dlc=6)], 40, 200000000, 203000000)["reason"]
        == "MALFORMED_FRAME"
    )


@pytest.mark.parametrize(
    "rows,result,code",
    [
        ([frame()], "RESPONSE_MATCHED", 0),
        ([frame(41, 200000000)], "RESPONSE_MATCHED", 0),
        ([frame(41, 300000000)], "RESPONSE_MATCHED", 0),
        ([frame(41, 300000001)], "RESPONSE_LATE", 9),
        ([frame(40, 200000000)], "TAG_CONFLICT", 10),
        ([frame(41, 199999999)], "TAG_CONFLICT", 10),
        ([frame(41), frame()], "TAG_CONFLICT", 10),
        ([frame(data=OK[:-1] + b"\x02")], "RESPONSE_STATUS", 9),
        ([frame(data=OK[:-1])], "RESPONSE_LENGTH", 9),
        ([frame(data=OK[:4])], "TAG_UNREADABLE", 10),
        (
            [
                frame(41, data=bytes.fromhex("5A 81 11 22 33 45 00")),
                frame(42, extended=True),
                frame(43, data=b"", remote=True),
            ],
            "NO_RESPONSE_IN_WINDOW",
            9,
        ),
        ([], "NO_RESPONSE_IN_WINDOW", 9),
        ([frame(41), frame(42, 203000000)], "INVALID_TIME", 10),
    ],
)
def test_match(rows, result, code):
    spec = load_action(EX / "bench_echo.json")
    r = match_response(spec, TAG, rows, 40, 200000000, 203000000)
    assert (r["reason"], r["exit_code"]) == (result, code)
    if result == "RESPONSE_MATCHED":
        assert r["rx"]["observed_delay_ns"] == rows[0].ns - 200000000


def test_offline_cli(monkeypatch, tmp_path, capsys):
    def forbid(*a, **kw):
        pytest.fail("离线命令不得访问 IPC 或 DLL")

    monkeypatch.setattr(ipc, "request", forbid)
    monkeypatch.setattr(ipc, "listen", forbid)
    monkeypatch.setattr(zlg_vci, "load_sdk", forbid)
    monkeypatch.chdir(tmp_path)
    for args, code in [
        (["tx", "preview", "--spec", EX / "bench_echo.json"], 0),
        (["tx", "preview", "--spec", EX / "bench_mark.json"], 0),
        (["tx", "preview", "--spec", EX / "bench_mark.json", "--data", "00"], 2),
        (
            [
                "tx",
                "run",
                "--session",
                "s",
                "--slot",
                "1",
                "--digest",
                "d",
                "--output",
                "out",
                "--id",
                "1",
            ],
            2,
        ),
        (["tx", "verify", "--dir", "absent"], 6),
        (["service", "run", "--tx-spec", EX / "bench_echo.json"], 2),
        (["service", "start", "--tx-spec", EX / "bench_echo.json", "--tx-sha256", "bad"], 2),
        (["service", "run", "--tx-spec", EX / "bench_echo.json", "--tx-sha256", "bad"], 8),
        (["connect", "--mode", "normal", "--channel", "0", "--tx-digest", "d"], 2),
    ]:
        monkeypatch.setattr(sys, "argv", ["pe-monitor", *map(str, args), "--json"])
        assert main() == code
        response = capsys.readouterr()
        assert not response.err and json.loads(response.out)["exit_code"] == code
        assert not list(tmp_path.iterdir())
