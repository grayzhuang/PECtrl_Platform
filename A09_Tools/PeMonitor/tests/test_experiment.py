"""独立进程核对脚本退出码、原始记录来源和每轮结果。"""

import json
import sqlite3
import subprocess
import sys
from pathlib import Path

import pytest
from test_checks import fixture_db

SCRIPT = Path(__file__).resolve().parents[1] / "examples/can_smoke.py"


def invoke(path, out, *extra):
    p = subprocess.run(
        [
            sys.executable,
            str(SCRIPT),
            "--file",
            str(path),
            "--output",
            str(out),
            "--frame",
            "std-data",
            "--id",
            "224",
            "--dlc",
            "7",
            "--max-silence-ms",
            "100",
            "--expected-ms",
            "10",
            "--tolerance-ms",
            "0.2",
            "--json",
            *extra,
        ],
        capture_output=True,
        timeout=30,
    )
    data = json.loads(p.stdout)
    assert data["exit_code"] == p.returncode
    if out.is_dir() and p.returncode not in (2, 5):
        assert data == json.loads((out / "result.json").read_text(encoding="utf-8"))
    return data


def test_repeat(tmp_path):
    path = tmp_path / "中文 记录.sqlite"
    fixture_db(path, [1, 101, 201]).close()
    out = tmp_path / "记录 01"
    r = invoke(path, out)
    assert r["result"] == "PASS" and r["steps"]["wait"]["result"] == "NOT_RUN"
    saved = (out / "result.json").read_bytes()
    assert invoke(path, out)["exit_code"] == 5
    assert (out / "result.json").read_bytes() == saved
    rejected = tmp_path / "bad"
    assert invoke(path, rejected, "--modulus", "256", "--byte", "4")["exit_code"] == 2
    assert not rejected.exists()
    assert invoke(path, rejected, "--duration", "3")["exit_code"] == 2
    assert not rejected.exists()
    assert (
        invoke(path, tmp_path / "fail", "--modulus", "256", "--step", "1", "--byte", "4")[
            "exit_code"
        ]
        == 9
    )
    assert invoke(path, tmp_path / "again")["result"] == "PASS"


@pytest.mark.parametrize("case,code", [("absent", 9), ("short", 10), ("lost", 6), ("missing", 5)])
def test_no_false_pass(tmp_path, case, code):
    path = tmp_path / "data.sqlite"
    if case != "missing":
        fixture_db(path, [1, 101, 201] if case != "short" else [1]).close()
        with sqlite3.connect(path) as db:
            if case == "absent":
                db.execute("update frames set can_id=225")
            elif case == "lost":
                db.execute("update frames set can_id=225 where seq=2")
                db.execute("delete from frames where seq=2")
        db.close()
    r = invoke(path, tmp_path / "run")
    assert r["exit_code"] == code
    if case == "absent":
        assert r["reason"] == "TARGET_ABSENT" and r["steps"]["period"]["result"] == "NOT_RUN"
    if case == "lost":
        assert r["steps"]["presence"]["first_gap"] == 2


def test_invalid_child_and_wait(monkeypatch):
    from runpy import run_path

    from pe_monitor.config import MonitorError

    ns = run_path(str(SCRIPT))
    for raw in (
        b"not json",
        b'{"exit_code":0,"result":"FAIL","reason":"BAD"}',
        b'{"exit_code":9,"result":"PASS","reason":"WRONG"}',
    ):
        monkeypatch.setattr(
            subprocess, "run", lambda *a, **kw: subprocess.CompletedProcess(a, 0, raw, b"")
        )
        with pytest.raises(MonitorError) as e:
            ns["run_cli"]("check")
        assert e.value.code == 1
    r = ns["summarize"](
        {"wait": {"exit_code": 4, "result": "NO_MATCH"}, "capture": {"result": "NOT_RUN"}}
    )
    assert r == dict(result="FAIL", reason="TARGET_TIMEOUT", exit_code=9)
    r = ns["summarize"](
        {
            "length": {"exit_code": 9, "result": "FAIL", "reason": "DLC_MISMATCH"},
            "period": {"exit_code": 10, "result": "INCONCLUSIVE", "reason": "TOO_FEW_INTERVALS"},
        }
    )
    assert r["exit_code"] == 10
