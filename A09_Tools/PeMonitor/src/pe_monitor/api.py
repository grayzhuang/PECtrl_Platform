"""只读客户端。附加已有会话或打开本地文件，不执行管理操作。"""

import time

from .analysis import Timeline, matches, scan, select_ids
from .checks import check_rows, duration_ns, make_rule, match_wait, target
from .client import Client
from .config import MonitorError
from .protocol import Frame
from .storage.reader import Capture

__all__ = ["Capture", "MonitorClient"]


def require_raw(client):
    caps = client.query("hello").get("capabilities", {})
    if not caps.get("raw"):
        raise MonitorError("当前服务不支持 RAW 或速率配置，请先核实服务版本", 7)
    return caps


def pages(client, method, **args):
    """按扫描边界推进，即使整页均未命中也要读取下一页。"""
    while True:
        page = client.query(method, **args)
        yield page
        if page["next_after_seq"] >= page["through_seq"]:
            return
        if page["next_after_seq"] == args.get("after_seq"):
            raise MonitorError("服务未推进扫描游标", 7)
        args.update(
            after_seq=page["next_after_seq"],
            through_seq=page["through_seq"],
            as_of_ns=page["as_of_ns"],
        )


def collect(paged):
    result = None
    for part in paged:
        if result is None:
            result = part.copy()
        else:
            result["rows"].extend(part["rows"])
            result["next_after_seq"] = part["next_after_seq"]
            result["gap"] = result["gap"] or part["gap"]
            result["truncated"] |= part["truncated"]
    return result


def frame_from_row(row):
    return Frame(**{k: bytes.fromhex(row[k]) if k == "data" else row[k] for k in Frame._fields})


class MonitorClient:
    @classmethod
    def attach(cls, session_id, view="raw", *, client=None):
        if not session_id or view not in ("raw", None):
            raise MonitorError("需要已有会话编号和可用视图")
        c = client or Client()
        require_raw(c)
        state = c.query("status", session=session_id)
        return cls(c, session_id, state, view)

    def __init__(self, client, session_id, state, view):
        self.client = client
        self.instance = getattr(client, "service_id", None)
        self.session_id = session_id
        self.state = state
        self.view = view
        self.window = {}

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.client = None

    def _live_status(self):
        if self.client is None:
            raise MonitorError("观察端已关闭", 7)
        state = self.client.query("status", session=self.session_id)
        if (
            getattr(self.client, "service_id", None) != self.instance
            or state.get("session_id") != self.session_id
        ):
            raise MonitorError("服务或会话已更换", 8)
        if state["state"] != "Monitoring":
            raise MonitorError(state.get("error") or "采集已中断", 3, window=self.window.copy())
        return state

    def _live_window(self, duration, *, raw=True, window=None):
        """冻结接收边界，追赶处理队列。只读有界增量，不回取旧窗口。"""
        span = duration_ns(duration)
        w = self.window = {} if window is None else window
        initial = self._live_status()
        cursor = initial["received"]
        start = initial["host_ns"]
        deadline = start + span
        lost = initial["process_queue"]["lost"]
        w.update(
            after_seq=cursor,
            start_ns=start,
            end_ns=deadline,
            first_seq=None,
            through_seq=cursor,
            gap=None,
            truncated=False,
        )
        w["lost_at_start"] = lost
        clock = Timeline(initial.get("tick_ns"))
        final = None
        while True:
            remaining = (deadline - time.monotonic_ns()) / 1e9
            time.sleep(min(0.05, max(0, remaining)) if final is None else 0.005)
            state = self._live_status()
            if not raw and state.get("decoder_error"):
                raise MonitorError("默认解释已中断", 7, window=w.copy())
            if final is None and state["host_ns"] >= deadline:
                final = state["received"]
            upper = state["as_of_seq"]
            if final is not None:
                upper = min(upper, final)
            if upper > cursor:
                for page in pages(
                    self.client,
                    "frames",
                    session=self.session_id,
                    raw=raw,
                    after_seq=cursor,
                    through_seq=upper,
                    by_seq=True,
                ):
                    w["gap"] = w["gap"] or page["gap"]
                    w["truncated"] |= page["truncated"]
                    for row in page["rows"]:
                        if not start < row["ns"] <= deadline:
                            continue
                        f = frame_from_row(row)
                        clock.advance(f)
                        w["first_seq"] = w["first_seq"] or f.seq
                        w["through_seq"] = f.seq
                        yield f, clock, row
                    cursor = page["next_after_seq"]
            if state["process_queue"]["lost"] != lost:
                w["truncated"] = True
            if final is not None and cursor >= final:
                break
            if time.monotonic_ns() >= deadline + 1000000000:
                w["truncated"] = True
                break
        self._live_status()

    def wait(self, *, timeout, can_id=None, frame=None, signal=None, changed=False):
        """等待第一条新报文或两个新鲜有效值之间的首次变化。"""
        expiry = signal_id = None
        if signal is None:
            if changed:
                raise MonitorError("--changed 需要指定信号")
            selector = target(can_id, frame)
        else:
            if not changed or can_id is not None or frame is not None:
                raise MonitorError("信号变化条件与报文条件互斥")
            if self.client is None:
                raise MonitorError("观察端已关闭", 7)
            meta = self.client.query("profile", session=self.session_id)["meta"].get(signal)
            if not meta:
                raise MonitorError("当前会话未定义该信号")
            signal_id = meta.get("can_id")
            expiry = duration_ns(meta["expiry_ms"], "ms")
            selector = {"signal": signal, "changed": True}
        rows = self._live_window(timeout, raw=signal is None)
        hit = match_wait(rows, selector, expiry, signal_id)
        if hit:
            state = self._live_status()
            self.window["truncated"] |= (
                state["process_queue"]["lost"] != self.window["lost_at_start"]
            )
            self.window["end_ns"] = hit["ns"]
        if self.window["gap"] or self.window["truncated"]:
            outcome, reason, code = "INCONCLUSIVE", "INSUFFICIENT_COVERAGE", 10
        elif hit:
            outcome, reason, code = "MATCHED", "TARGET_SEEN", 0
        else:
            outcome, reason, code = "NO_MATCH", "TARGET_TIMEOUT", 4
        return dict(
            result_version=2,
            operation="wait",
            source="session",
            session_id=self.session_id,
            selector=selector,
            window=self.window,
            sample=hit,
            result=outcome,
            reason=reason,
            exit_code=code,
        )

    def check(self, kind, *, can_id, frame, duration, **options):
        spec = make_rule(kind, can_id, frame, **options)
        info = dict(
            source="session",
            session_id=self.session_id,
            channel=self.state["channel"],
            bitrate=self.state["bitrate"],
        )
        window = {}
        rows = self._live_window(duration, window=window)
        return check_rows(spec, ((f, t) for f, t, _ in rows), info, window)

    def _pages(self, *, seconds=None, duration=None, from_seq=None, to_seq=None):
        if self.client is None:
            raise MonitorError("观察端已关闭", 7)
        by_seq = from_seq is not None or to_seq is not None
        if sum((by_seq, seconds is not None, duration is not None)) > 1:
            raise MonitorError("观察时长、历史窗口和序号范围互斥")
        args = {"session": self.session_id, "raw": self.view == "raw"}
        w = self.window = {
            "gap": None,
            "truncated": False,
            "first_seq": None,
            "last_seq": None,
        }
        if by_seq:
            if type(from_seq) is not int or type(to_seq) is not int or not 1 <= from_seq <= to_seq:
                raise MonitorError("须提供有效的首尾序号")
            args.update(after_seq=from_seq - 1, through_seq=to_seq, by_seq=True)
            w.update(requested_first_seq=from_seq, requested_last_seq=to_seq)
        elif duration is not None:
            if not 0 < duration < 1e8:
                raise MonitorError("观察时长无效")
            initial = self.client.query("status", session=self.session_id)
            if initial.get("state") in ("Error", "Closing"):
                raise MonitorError(initial.get("error") or "采集已中断", 3)
            deadline = initial["host_ns"] + round(duration * 1e9)
            args.update(after_seq=initial["as_of_seq"], by_seq=True)
            w.update(after_seq=args["after_seq"], deadline_ns=deadline)
        else:
            seconds = 2 if seconds is None else seconds
            if not 0 < seconds <= 60:
                raise MonitorError("历史窗口超限")
            args.update(seconds=seconds)
            w.update(seconds=seconds)
        while True:
            if duration is not None:
                remaining = (deadline - time.monotonic_ns()) * 1e-9
                time.sleep(max(0, min(0.1, remaining)))
            for page in pages(self.client, "frames", **args):
                w.update(
                    through_seq=page["through_seq"],
                    as_of_ns=page["as_of_ns"],
                    oldest_seq=page["oldest_seq"],
                    tick_ns=page["tick_ns"],
                )
                w["truncated"] |= page["truncated"] or (by_seq and page["through_seq"] < to_seq)
                w["gap"] = w["gap"] or page["gap"]
                if duration is not None:
                    page["rows"] = [r for r in page["rows"] if r["ns"] <= deadline]
                if page["rows"]:
                    w["first_seq"] = w["first_seq"] or page["rows"][0]["seq"]
                    w["last_seq"] = page["rows"][-1]["seq"]
                yield page
            # 离线式复查可读错误会话的历史。计时观察还须证明采集持续到本轮截止。
            if duration is None:
                break
            state = self.client.query("status", session=self.session_id)
            if state.get("state") in ("Error", "Closing"):
                w.update(interrupted=True, error=state.get("error") or "采集已中断")
                break
            if w["as_of_ns"] >= deadline:
                break
            args["after_seq"] = w["through_seq"]

    def _timed(self, **window):
        t = Timeline(self.state.get("tick_ns"))
        for page in self._pages(**window):
            for row in page["rows"]:
                f = frame_from_row(row)
                t.tick = page["tick_ns"]
                t.advance(f)
                yield f, t

    def iter_frames(self, can_id=None, frame=None, *, ids=None, **window):
        ids = select_ids(can_id, ids, frame)
        for f, _ in self._timed(**window):
            if matches(f, ids, frame):
                yield f

    def frames(self, ids=None, frame=None, **window):
        ids = select_ids(None, ids, frame)
        rows = []
        for part in self._pages(**window):
            rows.extend(r for r in part["rows"] if matches(frame_from_row(r), ids, frame))
        return dict(
            self.window,
            rows=rows,
            next_after_seq=self.window["through_seq"],
            session_id=self.session_id,
            bitrate=self.state.get("bitrate"),
            result_version=2,
        )

    def discover(self, can_id=None, frame=None, *, ids=None, _inspect=False, **window):
        ids = select_ids(can_id, ids, frame)
        result = scan(self._timed(**window), ids, frame, _inspect)
        return dict(
            result,
            source="session",
            session_id=self.session_id,
            bitrate=self.state.get("bitrate"),
            window=self.window,
            gap=self.window["gap"],
            truncated=self.window["truncated"],
        )

    def inspect(self, can_id=None, **kwargs):
        return self.discover(can_id, _inspect=True, **kwargs)
