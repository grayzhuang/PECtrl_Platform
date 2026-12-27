# SPDX-License-Identifier: Apache-2.0
"""CTest 与 pytest 共用的单用例入口。每次进程只装入一个测试模块。"""
import ctypes
import sys
from pathlib import Path

# 进程级错误与 C 断言、选择项错误分开上报。
LOAD_ERROR = 10
CONFIG_ERROR = 11


def run(path, selector, profile):
    try:
        module = ctypes.CDLL(str(Path(path).resolve()))
        actual = (ctypes.c_char * 3).in_dll(module, "Test_Profile").value
        step = module.Test_Case_Step
    except (OSError, AttributeError, ValueError) as exc:
        print(f"LOAD_ERROR {path} {exc}", file=sys.stderr)
        return LOAD_ERROR
    if actual != profile.encode("ascii"):
        print(f"CONFIG_ERROR {path} UT/IT={actual!r}, expected {profile}", file=sys.stderr)
        return CONFIG_ERROR
    step.argtypes = [ctypes.c_char_p]
    step.restype = ctypes.c_int
    try:
        status = step(selector.encode("ascii"))
    except OSError as exc:
        # Windows 上部分本机异常会由 ctypes 转成 OSError。
        print(f"CRASH {path} {selector} {exc}", file=sys.stderr)
        return 12
    if status == 2:
        print(f"UNKNOWN_CASE {path} {selector}", file=sys.stderr)
    return status


if __name__ == "__main__":
    raise SystemExit(run(*sys.argv[1:]))
