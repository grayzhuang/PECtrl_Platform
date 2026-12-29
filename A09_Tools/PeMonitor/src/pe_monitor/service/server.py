"""管理操作串行，查询直接读取指定会话的快照。"""

import time
import uuid
from collections import OrderedDict
from pathlib import Path
from threading import Lock

from ..config import MonitorError, load_config, profile_path
from ..core.session import Session
from ..hardware.zlg_vci import BIT_TIMING, ZlgCanSource
from ..protocol import describe, load_profile

MANAGE = {"connect", "disconnect", "record.start", "record.stop", "shutdown"}
READ = {
    "hello",
    "status",
    "snapshot",
    "faults",
    "stats",
    "events",
    "recent",
    "frames",
    "record.status",
    "profile",
    "request.status",
}


class Server:
    def __init__(self, source=ZlgCanSource, profiles=profile_path):
        self.id = uuid.uuid4().hex
        self.source, self.profiles = source, profiles
        self.session = None
        self.lock = Lock()
        self.cache = OrderedDict()
        self.stopping = False
        self.last = time.monotonic()

    def should_exit(self):
        return self.stopping or (
            self.session is None and not self.lock.locked() and time.monotonic() - self.last >= 60
        )

    def dispatch(self, msg):
        self.last = time.monotonic()
        if not isinstance(msg, dict):
            msg = {}
        rid = msg.get("request_id")
        result = {"version": 1, "request_id": rid, "service_id": self.id, "ok": False}
        s = self.session
        result["session_id"] = s.id if s else None
        try:
            if msg.get("version") != 1 or not isinstance(rid, str) or not 0 < len(rid) <= 128:
                raise MonitorError("协议或请求号无效", 7)
            if set(msg) - {"version", "request_id", "service_id", "method", "params"}:
                raise MonitorError("未知请求字段")
            method, p = msg["method"], msg["params"]
            if not isinstance(p, dict) or method not in MANAGE | READ:
                raise MonitorError("不支持此操作")
            fields = {
                "connect": {
                    "channel",
                    "mode",
                    "index",
                    "profile",
                    "bitrate",
                    "expected_default",
                },
                "request.status": {"id"},
                "record.start": {"output", "duration", "origin", "notes"},
                "record.stop": {"record_id"},
                "recent": {
                    "after_seq",
                    "through_seq",
                    "signals",
                    "seconds",
                    "limit",
                    "as_of_ns",
                },
                "frames": {
                    "after_seq",
                    "through_seq",
                    "seconds",
                    "limit",
                    "as_of_ns",
                    "ids",
                    "frame",
                    "raw",
                    "by_seq",
                },
                "stats": {"ids", "frame"},
            }
            if set(p) - {"session"} - fields.get(method, set()):
                raise MonitorError("未知参数")
            if method in MANAGE:
                if msg.get("service_id") != self.id:
                    raise MonitorError("服务实例已更换", 8)
                with self.lock:
                    if rid in self.cache:
                        original, reply = self.cache[rid]
                        if original != msg:
                            raise MonitorError("请求号已使用", 8)
                        return reply
                    try:
                        value = self.manage(method, **p)
                    except (
                        MonitorError,
                        ValueError,
                        OSError,
                        TypeError,
                        KeyError,
                    ) as exc:
                        result.update(error=str(exc), code=getattr(exc, "code", 2))
                    else:
                        result.update(
                            ok=True,
                            result=value,
                            session_id=self.session.id if self.session else None,
                        )
                    self.cache[rid] = msg, result
                    if len(self.cache) > 128:
                        self.cache.popitem(last=False)
            else:
                result.update(ok=True, result=self.query(s, method, **p))
        except (
            MonitorError,
            OSError,
            KeyError,
            ValueError,
            TypeError,
            OverflowError,
        ) as exc:
            result.update(error=str(exc), code=getattr(exc, "code", 2))
        return result

    def manage(self, method, session=None, **p):
        s = self.session
        if self.stopping or session != (s.id if s else None):
            raise MonitorError("会话已更换", 8)
        if method == "shutdown":
            if s:
                raise MonitorError("请先断开设备", 8)
            self.stopping = True
            return "Stopping"
        if method == "connect":
            if s:
                raise MonitorError("已有连接，请附加", 8)
            alias, channel, mode, index = (
                p.get("profile"),
                p["channel"],
                p["mode"],
                p.get("index", 0),
            )
            if (
                mode not in ("listen", "normal")
                or type(channel) != int
                or channel not in (0, 1)
                or type(index) != int
                or not 0 <= index <= 255
            ):
                raise MonitorError("设备配置无效")
            bitrate = (
                p["bitrate"] if "bitrate" in p else load_config().get("default_bitrate", 1000000)
            )
            if type(bitrate) is not int or bitrate not in BIT_TIMING:
                raise MonitorError(f"波特率无效，可选 bit/s {list(BIT_TIMING)}")
            if "expected_default" in p and p["expected_default"] != bitrate:
                raise MonitorError("本机默认速率已变化，请刷新后选择", 8)
            if alias is not None and (not isinstance(alias, str) or not alias):
                raise MonitorError("协议别名无效")
            try:
                profile = load_profile(self.profiles(alias)) if alias else None
            except (OSError, KeyError, ValueError, TypeError, AttributeError) as exc:
                raise MonitorError(f"协议配置无效 {exc}") from exc
            self.session = s = Session(
                profile,
                self.source(),
                {
                    "profile": alias,
                    "bitrate": bitrate,
                    "channel": channel,
                    "mode": mode,
                    "index": index,
                },
            )
            try:
                s.connect()
            except Exception:
                if s.done.is_set() and not s.rx.is_alive() and not s.close_error:
                    self.session = None
                raise
            return s.status()
        if not s or not session:
            raise MonitorError("请指定在线会话", 8)
        if method == "disconnect":
            s.disconnect()
            self.session = None
            return s.status()
        if method == "record.start":
            path = Path(p["output"])
            if not path.is_absolute() or path.drive.startswith("\\\\"):
                raise MonitorError("需要本机绝对路径")
            if len(p.get("notes", "")) > 4096 or len(p.get("origin", "")) > 32:
                raise MonitorError("实验信息过长")
            return s.start_record(**p)
        return s.stop_record(**p)

    def query(self, s, method, session=None, **p):
        if session is not None and (not s or session != s.id):
            raise MonitorError("目标会话已失效", 8)
        if method == "hello":
            # 配置文件修改或损坏不能妨碍已有会话的状态查询与关闭。
            try:
                rate = load_config().get("default_bitrate", 1000000)
            except (OSError, ValueError):
                rate = None
            return {
                "instance": self.id,
                "session": s.id if s else None,
                "capabilities": {
                    "raw": True,
                    "bitrates": list(BIT_TIMING),
                    "default_bitrate": rate if type(rate) is int and rate in BIT_TIMING else None,
                },
            }
        if method == "request.status":
            cached = self.cache.get(p["id"])
            if cached is None:
                raise MonitorError("尚未确定或请求号已过期，请查询会话现状", 4)
            return cached[1]
        if method == "status":
            return s.status() if s else {"state": "Idle", "session_id": None}
        if not s:
            raise MonitorError("无活动设备", 4)
        if method == "profile":
            return describe(s.profile)
        if method == "stats":
            return s.monitor.statistics(**p, limit=768)
        if method == "record.status":
            return s.rec.status() if s.rec else {"state": "Idle"}
        if method in ("recent", "faults") and s.profile is None:
            raise MonitorError("RAW 会话未解析信号或产品故障，请使用 frames 或 discover")
        if method in ("frames", "recent"):
            return s.monitor.read_since(method, now=p.pop("as_of_ns", None), **p)
        data = s.monitor.snapshot(disconnected=s.state != "Monitoring")
        if method == "faults":
            return {k: data[k] for k in ("as_of_seq", "last_fault", "last_fault_bits", "events")}
        if method == "events":
            return data["events"]
        return data
