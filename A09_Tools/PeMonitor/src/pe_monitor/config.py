"""本机配置与静态检查。"""

import ctypes as c
import importlib.util
import os
import struct
import tomllib
from pathlib import Path

ROOT = Path(os.getenv("LOCALAPPDATA", Path.home())) / "PeMonitor"
DEMO = Path(__file__).parent / "examples" / "demo.toml"


class MonitorError(Exception):
    def __init__(self, message, code=2):
        super().__init__(message)
        self.code = code


def load_config():
    path = Path(os.environ.get("PE_MONITOR_CONFIG", ROOT / "config.toml"))
    return tomllib.loads(path.read_text("utf-8-sig")) if path.exists() else {}


def profile_path(alias):
    if alias == "demo":
        return DEMO
    value = load_config().get("profiles", {}).get(alias)
    if not value:
        raise MonitorError(f"未登记配置 {alias}")
    return Path(value)


def check_manifest(file):
    """仅解析 DLL 嵌入的并行程序集清单，不调用 DLL 入口。"""

    class Context(c.Structure):
        _fields_ = [
            ("size", c.c_ulong),
            ("flags", c.c_ulong),
            ("path", c.c_wchar_p),
            ("arch", c.c_ushort),
            ("lang", c.c_ushort),
            ("directory", c.c_wchar_p),
            ("resource", c.c_void_p),
            ("app", c.c_wchar_p),
            ("module", c.c_void_p),
        ]

    kernel = c.WinDLL("kernel32", use_last_error=True)
    kernel.CreateActCtxW.restype = c.c_void_p
    kernel.CreateActCtxW.argtypes = [c.POINTER(Context)]
    kernel.ReleaseActCtx.argtypes = [c.c_void_p]
    kernel.ReleaseActCtx.restype = None
    ctx = Context(size=c.sizeof(Context), flags=8, path=str(file), resource=2)
    h = kernel.CreateActCtxW(c.byref(ctx))
    if h == c.c_void_p(-1).value:
        code = c.get_last_error()
        # 无嵌入清单的发行版由加载器处理，不能当作已验证其依赖。
        if code in (1812, 1813, 1814, 1815):
            return "no_manifest"
        raise MonitorError(f"{file.name} 并行组件配置错误 {code}，请核对配套运行库")
    kernel.ReleaseActCtx(h)
    return "resolved"


def check_sdk():
    root = Path(load_config().get("sdk", ""))
    if not root.is_absolute() or struct.calcsize("P") != 8:
        raise MonitorError("需要 x64 Python 与 SDK 绝对目录")
    dll = root / "ControlCAN.dll"
    for file in [dll, root / "kerneldlls" / "usbcan.dll"]:
        with file.open("rb") as f:
            f.seek(60)
            f.seek(int.from_bytes(f.read(4), "little"))
            if f.read(6) != b"PE\0\0d\x86":
                raise MonitorError(f"需要匹配的 x64 动态库 {file.name}")
    return dll


def doctor():
    from .protocol import load_profile

    deps = ["cantools", "numpy", "PySide6", "pyqtgraph", "win32pipe"]
    result = {
        "python_bits": struct.calcsize("P") * 8,
        "missing": [d for d in deps if not importlib.util.find_spec(d)],
    }
    try:
        dll = check_sdk()
        result["sdk"] = str(dll)
        if os.name == "nt":
            result["manifests"] = {
                p.name: check_manifest(p) for p in (dll, dll.parent / "kerneldlls" / "usbcan.dll")
            }
    except (OSError, MonitorError) as exc:
        result["sdk_error"] = str(exc)
    result["profiles"] = {
        p: load_profile(profile_path(p)).name for p in ["demo", *load_config().get("profiles", {})]
    }
    return result
