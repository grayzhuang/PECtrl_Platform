# SPDX-License-Identifier: Apache-2.0
"""以 CTest 生成的登记为准，供日常回归及逐用例覆盖率共用。"""
from dataclasses import dataclass
import json
import os
import re
from pathlib import Path
import subprocess
import time

RUNNER = Path(__file__).resolve().with_name("case_runner.py")


@dataclass(frozen=True)
class Case:
    name: str
    labels: tuple
    command: tuple
    image: Path
    timeout: float

    @property
    def library(self):
        return self.image != Path(self.command[0])


def catalog(build, config=None, expected=None):
    build = Path(build).resolve()
    cache = {}
    for line in (build / "CMakeCache.txt").read_text(encoding="utf8").splitlines():
        if line and line[0] not in "#/" and "=" in line:
            key, value = line.split("=", 1)
            cache[key.split(":")[0]] = value
    if Path(cache["CMAKE_HOME_DIRECTORY"]).resolve() != RUNNER.parents[2]:
        raise ValueError(f"{build} 不属于本检出")
    bits = dict.fromkeys(("0", "OFF", "NO", "FALSE", "N"), "0")
    bits.update(dict.fromkeys(("1", "ON", "YES", "TRUE", "Y"), "1"))
    profile = "".join(bits[cache[key].upper()] for key in ("PE_UNIT_TEST", "PE_INTEGRATION_TEST"))
    if expected and expected != profile:
        raise ValueError(f"{build} UT/IT={profile}，期望 {expected}")
    fixed = cache.get("CMAKE_BUILD_TYPE")
    if config and fixed and config.lower() != fixed.lower():
        raise ValueError(f"{build} 编译配置为 {fixed}，期望 {config}")
    config = config or fixed or "Release"
    args = [cache["CMAKE_CTEST_COMMAND"], "--test-dir", build, "-C", config, "-N", "--show-only=json-v1"]
    data = json.loads(subprocess.check_output(args))
    cases = []
    seen = set()
    for test in data["tests"]:
        name = test["name"]
        if not re.fullmatch(r"[A-Za-z0-9_]+", name):
            raise ValueError(f"无效用例名 {name}")
        if name in seen:
            raise ValueError(f"重复登记 {name}")
        seen.add(name)
        props = {entry["name"]: entry["value"] for entry in test["properties"]}
        cmd = tuple(test.get("command", []))
        if not cmd:
            raise ValueError(f"{name} 无可执行命令，核对配置和构建产物")
        if len(cmd) == 7 and cmd[1:3] == ("-I", "-B") and Path(cmd[3]).resolve() == RUNNER:
            image = Path(cmd[4])
            if cmd[-1] != profile:
                raise ValueError(f"{name} 登记配置 {cmd[-1]} 与缓存 {profile} 不符")
        else:
            image = Path(cmd[0])
            if image.stem not in ("pe_demo", "pe_export_motor"):
                raise ValueError(f"{name} 不是本工程的测试库或工具命令")
        if not image.resolve().is_relative_to(build):
            raise ValueError(f"{name} 指向其他构建目录 {image}")
        cases.append(Case(name, tuple(props["LABELS"]), cmd, image, props["TIMEOUT"]))
    if not cases:
        raise ValueError(f"{build} 没有登记用例")
    return profile, config, cases


def classify(case, code):
    if not case.library:
        # unknown_motor 专门检查拒绝编号，其他异常退出不能替代该结果。
        expected = 2 if case.name == "unknown_motor" else 0
        return "PASS" if code == expected else "FAIL"
    return {0: "PASS", 1: "FAIL", 2: "UNKNOWN_CASE", 10: "LOAD_ERROR",
            11: "CONFIG_ERROR"}.get(code, "CRASH")


def execute(case, folder, profile_file=None):
    """一次调用启动一个新进程。程序只写本例的日志、临时目录和可选原始覆盖记录。"""
    folder = Path(folder).resolve()
    folder.mkdir(parents=True)
    env = os.environ.copy()
    env.update(TEMP=str(folder), TMP=str(folder), TMPDIR=str(folder))
    if profile_file is not None:
        env["LLVM_PROFILE_FILE"] = str(Path(profile_file).resolve())
    started = time.monotonic()
    pid = code = None
    with (folder / "stdout.log").open("wb") as out, (folder / "stderr.log").open("wb") as err:
        try:
            with subprocess.Popen(case.command, cwd=folder, env=env, stdout=out, stderr=err,
                                  stdin=subprocess.DEVNULL) as child:
                pid = child.pid
                try:
                    code = child.wait(timeout=case.timeout)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                    status = "TIMEOUT"
                else:
                    status = classify(case, code)
        except OSError as exc:
            status = "LOAD_ERROR"
            err.write(str(exc).encode("utf8"))
    return dict(name=case.name, labels=case.labels, image=str(case.image), status=status,
                command=case.command, pid=pid, code=code, seconds=round(time.monotonic() - started, 6))
