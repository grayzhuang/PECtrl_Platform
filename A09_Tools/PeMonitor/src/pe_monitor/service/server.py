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

MANAGE = {
    "connect",
    "disconnect",
    "record.start",
    "record.stop",
    "shutdown",
    "tx.prepare",
    "tx.commit",
    "tx.cancel",
}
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
    "tx.status",
}


class Server:
    def __init__(self, source=ZlgCanSource, profiles=profile_path, *, action=None):
        self.action = action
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
                    "tx_digest",
                    "tx_limit",
                },
                "tx.prepare": {"slot", "digest", "output"},
                "tx.commit": {"slot", "task", "ticket"},
                "tx.cancel": {"slot", "task"},
                "tx.status": {"slot"},
                "request.status": {"id"},
                "record.start": {"output", "duration", "origin", "notes", "rx_trace"},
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
                    # 重查管理结果只允许恢复状态，不能补领票据或读取原始凭据。
                    safe = (
                        msg
                        if method != "tx.commit"
                        else {**msg, "params": {k: v for k, v in p.items() if k != "ticket"}}
                    )
                    if rid in self.cache:
                        original, reply = self.cache[rid]
                        if original != safe:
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
                    cached = result
                    if method == "tx.prepare" and result["ok"]:
                        cached = {
                            **result,
                            "result": {k: v for k, v in value.items() if k != "ticket"},
                        }
                    self.cache[rid] = safe, cached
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
                or type(channel) is not int
                or channel not in (0, 1)
                or type(index) is not int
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
            grant = None
            if "tx_digest" in p or "tx_limit" in p:
                from ..core.tx import Grant

                action = self.action
                if (
                    not action
                    or mode != "normal"
                    or "index" not in p
                    or "bitrate" not in p
                    or p.get("tx_digest") != action.digest
                    or (index, channel, bitrate) != (action.index, action.channel, action.bitrate)
                ):
                    raise MonitorError("未开通该发送动作或配置不匹配", 8)
                grant = Grant(action, p.get("tx_limit", 1), self.id)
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
                grant,
            )
            try:
                s.connect()
            except Exception:
                if s.done.is_set() and not s.rx.is_alive() and not s.close_error:
                    self.session = None
                raise
            if grant:
                self.action = None
            return s.status()
        if not s or not session:
            raise MonitorError("请指定在线会话", 8)
        if method.startswith("tx."):
            if not s.grant:
                raise MonitorError("只读会话", 8, reason="TX_UNAVAILABLE")
            if method == "tx.prepare":
                return s.grant.prepare(s, **p)
            with s.boundary:
                if not p.get("task"):
                    raise MonitorError("缺少任务号")
                job = s.grant.find(p["slot"], p["task"])
                if method == "tx.cancel":
                    return job.cancel()
                return job.commit(p["ticket"])
        if method == "disconnect":
            s.disconnect()
            self.session = None
            return s.status()
        if method == "record.start":
            trace = p.get("rx_trace", False)
            if type(trace) is not bool:
                raise MonitorError("rx_trace 仅允许布尔值")
            if trace and s.grant is not None:
                raise MonitorError("接收计时只允许普通只读会话", 8)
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
                    "tx_v1": True,
                    "rx_trace_v1": True,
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
        if method == "tx.status":
            if not session or not s or not s.grant:
                raise MonitorError("无对应实验会话", 8)
            with s.boundary:
                return s.grant.find(p["slot"]).status()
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
