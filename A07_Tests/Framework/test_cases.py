# SPDX-License-Identifier: Apache-2.0
"""在独立进程中运行已登记的测试，不在 pytest 主进程中加载被测库。"""
import pytest

from case_catalog import execute


def test_case(pe_case, pytestconfig):
    folder = pytestconfig.pe_folder / "cases" / pe_case.name
    result = execute(pe_case, folder)
    pytestconfig.pe_results[pe_case.name] = result
    if result["status"] != "PASS":
        detail = (folder / "stderr.log").read_text(encoding="utf8", errors="replace")
        pytest.fail(f"{pe_case.name} {result['status']} (exit={result['code']})\n"
                    f"{detail}\n{folder}", pytrace=False)
