# SPDX-License-Identifier: Apache-2.0
"""pytest 只调度与归档。每个参数项对应一个 CTest 登记，保留原用例内的组合调用。"""
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys

import pytest

from case_catalog import catalog


def pytest_addoption(parser):
    group = parser.getgroup("pectrl")
    group.addoption("--pe-build", type=Path, help="已构建的 PC 目录")
    group.addoption("--pe-config", help="多配置生成器的配置，默认 Release")
    group.addoption("--pe-profile", choices=["00", "10", "01", "11"], help="要求的 UT、IT 开关")
    group.addoption("--pe-label", action="append", default=[], help="按原标签取交集，可重复")
    group.addoption("--pe-case", action="append", default=[], help="指定完整用例名，可重复")
    group.addoption("--pe-results", type=Path, help="本轮新目录，拒绝复用旧结果")


@pytest.hookimpl(tryfirst=True)
def pytest_configure(config):
    opt = config.option
    if opt.pe_build is None:
        return
    try:
        profile, variant, cases = catalog(opt.pe_build, opt.pe_config, opt.pe_profile)
    except (OSError, KeyError, ValueError, subprocess.CalledProcessError) as exc:
        raise pytest.UsageError(str(exc)) from exc
    labels = set(opt.pe_label)
    names = set(opt.pe_case)
    selected = [c for c in cases if labels.issubset(c.labels) and (not names or c.name in names)]
    missing = names.difference(c.name for c in selected)
    if not selected or missing:
        raise pytest.UsageError(f"未匹配测试用例或标签 {sorted(missing or labels)}")
    now = datetime.now(timezone.utc)
    folder = opt.pe_results or opt.pe_build.parent / "TestResults" / now.strftime("%Y%m%dT%H%M%S_%fZ")
    config.pe_cases = selected
    config.pe_folder = folder.resolve()
    config.pe_results = {}
    config.pe_info = dict(started=now.isoformat(), build=str(opt.pe_build.resolve()), config=variant,
                          profile=profile, python=sys.executable, registered=len(cases),
                          labels=sorted(labels), names=sorted(names), folder=str(config.pe_folder))
    if not opt.collectonly:
        try:
            config.pe_folder.mkdir(parents=True)
        except OSError as exc:
            raise pytest.UsageError(str(exc)) from exc
        if not opt.xmlpath:
            opt.xmlpath = str(config.pe_folder / "junit.xml")


def pytest_generate_tests(metafunc):
    if "pe_case" not in metafunc.fixturenames:
        return
    if not hasattr(metafunc.config, "pe_cases"):
        raise pytest.UsageError("用 --pe-build 指定已构建的 PC 目录")
    metafunc.parametrize("pe_case", metafunc.config.pe_cases, ids=lambda case: case.name)


def pytest_sessionfinish(session, exitstatus):
    cfg = session.config
    if not hasattr(cfg, "pe_cases") or cfg.option.collectonly:
        return
    # 不以成功退出数替代登记集合。提前停止、异常、意外跳过必须可见。
    rows = [cfg.pe_results.get(c.name, dict(name=c.name, status="NOT_RUN")) for c in cfg.pe_cases]
    counts = Counter(r["status"] for r in rows)
    success = exitstatus == 0 and counts["PASS"] == len(rows)
    if not success and exitstatus == 0:
        session.exitstatus = pytest.ExitCode.TESTS_FAILED
    summary = dict(**cfg.pe_info, selected=len(rows), success=success, counts=counts, cases=rows)
    (cfg.pe_folder / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf8")


def pytest_terminal_summary(terminalreporter):
    cfg = terminalreporter.config
    if hasattr(cfg, "pe_folder") and not cfg.option.collectonly:
        terminalreporter.write_line(f"PECtrl {cfg.pe_info['profile']}  {cfg.pe_folder}")
