# SPDX-License-Identifier: Apache-2.0
"""调度器自身的反例。先完成默认 PC 构建，再单独运行，不计入产品用例数。"""
from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys

import pytest

from case_catalog import Case, catalog, classify, execute


HERE = Path(__file__).resolve().parent
BUILD = HERE.parents[1] / "Build/pc"


@pytest.fixture(scope="module")
def cases():
    _, _, items = catalog(BUILD, "Release", "00")
    return {item.name: item for item in items}


def test_runner_errors(cases, tmp_path):
    pi = cases["pi"]
    prefix = pi.command[:4]
    for image, name, flags, expected in (
        (tmp_path / "missing", "pi", "00", "LOAD_ERROR"),
        (pi.image, "pi", "11", "CONFIG_ERROR"),
        (pi.image, "missing", "00", "UNKNOWN_CASE"),
    ):
        probe = replace(pi, command=(*prefix, str(image), name, flags))
        assert execute(probe, tmp_path / expected)["status"] == expected
    assert execute(pi, tmp_path / "after")["status"] == "PASS"
    with pytest.raises(FileExistsError):
        execute(pi, tmp_path / "after")


def test_tool_refusal(cases):
    case = cases["unknown_motor"]
    assert classify(case, 2) == "PASS"
    for code in (0, 1, 3, -1):
        assert classify(case, code) != "PASS"


def test_process_boundaries(tmp_path):
    # 同一段代码两次都要从干净目录起步，进程退出后临时文件可单独查证。
    script = ("from pathlib import Path; import os,tempfile;"
              "assert Path(tempfile.gettempdir()).resolve()==Path.cwd().resolve();"
              "Path('pid').open('x').write(str(os.getpid()))")
    probe = Case("probe", (), (sys.executable, "-I", "-B", "-c", script), Path("probe"), 10)
    for folder in (tmp_path / "one", tmp_path / "two"):
        record = execute(probe, folder)
        assert record["status"] == "PASS"
        assert int((folder / "pid").read_text()) == record["pid"]
    for code, status in ((1, "FAIL"), (77, "CRASH")):
        child = replace(probe, command=(*probe.command[:-1], f"raise SystemExit({code})"))
        assert execute(child, tmp_path / status)["status"] == status
    slow = replace(probe, command=(*probe.command[:-1], "import time; time.sleep(5)"), timeout=0.1)
    assert execute(slow, tmp_path / "slow")["status"] == "TIMEOUT"


def test_incomplete_run(tmp_path):
    # 主动移除一个已选项，验证 pytest 自身返回成功时仍能拦住漏跑。
    out = tmp_path / "report"
    cmd = [sys.executable, "-B", "-m", "pytest", "-q", "-p", "no:cacheprovider",
           str(HERE / "test_cases.py"), "--pe-build", str(BUILD), "--pe-results", str(out),
           "--pe-case", "pi", "--pe-case", "invalid", "-k", "not invalid"]
    assert subprocess.run(cmd, timeout=40).returncode == pytest.ExitCode.TESTS_FAILED
    summary = json.loads((out / "summary.json").read_text(encoding="utf8"))
    assert not summary["success"] and summary["counts"] == {"PASS": 1, "NOT_RUN": 1}
