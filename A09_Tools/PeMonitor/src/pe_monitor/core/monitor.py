"""处理链只按原始顺序更新，客户端游标互不影响。"""

import threading
import time
from collections import Counter, deque

from ..analysis import (
    Intervals,
    Timeline,
    interval_result,
    matches,
    tag,
    validate_selector,
)
from ..config import MonitorError
from ..protocol import classify


class Monitor:
    def __init__(self, profile, tick_ns=None):
        self.profile, self.tick_ns = profile, tick_ns
        self.lock = threading.Lock()
        self.raw = deque(maxlen=26500)
        self.history = deque(maxlen=318000)
        self.latest, self.stats = {}, {}
        self.events = deque(maxlen=500)
        self.seq = self.first = self.segment = 0
        self.beat = self.last_fault = self.last_clock = None
        self.repeats = self.jumps = 0
        self.changed = None
        self.last_ns = 0
        self.timeline = Timeline(tick_ns)
        self.bins = self.omitted = 0
        self.decode_error = None
        self.classes = Counter()
        self.sources = set()
        self.mismatch = False

    def update(self, batch):
        with self.lock:
            for f in batch:
                if not self.seq:
                    self.first = f.seq
                t = self.timeline
                t.tick = self.tick_ns
                t.advance(f)
                self.sources.add(t.source)
                if t.segment != self.segment:
                    self.events.append((f.seq, f.ns, "时标或序号不连续"))
                    self.beat = self.changed = None
                self.seq, self.last_ns, self.segment = f.seq, f.ns, t.segment
                key = tag(f)
                if not self.decode_error:
                    try:
                        status, values = classify(f, self.profile)
                    except Exception as exc:  # noqa: BLE001  隔离解码器异常，保留原始流与报错。
                        self.decode_error = str(exc) or type(exc).__name__
                        self.events.append((f.seq, f.ns, "解码已停用 " + self.decode_error))
                        status, values = "decode_error", None
                else:
                    status, values = "decode_error", None
                self.classes[status] += 1
                if key not in self.stats and len(self.stats) < 4096:
                    self.stats[key] = Intervals()
                if key in self.stats:
                    self.bins += self.stats[key].observe(
                        f, t, status, self.bins < 65536, self.profile
                    )
                else:
                    self.omitted += 1
                self.raw.append((f.seq, f.ns, f, values, status, t.segment, t.source))
                if values is None:
                    continue
                self.history.append((f.seq, f.ns, values, self.segment))
                self._publish(f, values)
            cutoff = self.last_ns - 60_000_000_000
            while self.history and self.history[0][1] < cutoff:
                self.history.popleft()
            while self.raw and self.raw[0][1] < self.last_ns - 5_000_000_000:
                self.raw.popleft()

    def _publish(self, f, values):
        cfg = self.profile.cfg
        hb, fault = cfg.get("heartbeat"), cfg.get("fault")
        for key, (v, q) in values.items():
            if key == hb and v is not None:
                if key in self.latest and f.ns - self.latest[key][0] >= 100_000_000:
                    self.beat = None
                if self.beat == v:
                    self.repeats += 1
                else:
                    if self.beat is not None and (v - self.beat) % 256 != 1:
                        self.jumps += 1
                    self.changed = f.ns
                self.beat = v
            # 缺测仍发布信号质量，只有有效整数能更新上次故障字。
            if key == fault and q == "Valid" and type(v) is int and v != self.last_fault:
                self.events.append((f.seq, f.ns, f"故障字 {v:#010x}"))
                self.last_fault = v
            self.latest[key] = f.ns, v, q
        mirror = cfg.get("mirror")
        if mirror and all(k in values for k in mirror):
            self.mismatch = values[mirror[0]] != values[mirror[1]]

    def snapshot(self, now=None, disconnected=False):
        with self.lock:
            now = time.monotonic_ns() if now is None else now
            signals = {}
            for k, m in self.profile.meta.items() if self.profile else ():
                ns, v, q = self.latest.get(k, (None, None, "NotSeen"))
                age = (now - ns) / 1e6 if ns is not None else None
                if disconnected:
                    q = "Disconnected"
                elif self.decode_error:
                    q = "Invalid"
                elif age is not None and age >= m["expiry_ms"]:
                    q = "Stale"
                signals[k] = {
                    "value": v if q == "Valid" else None,
                    "quality": q,
                    "age_ms": age,
                }
            bits = self.profile.cfg.get("bits", {}) if self.profile else {}
            faults = [
                bits.get(str(i), f"未定义位 {i}")
                for i in range(32)
                if (self.last_fault or 0) & (1 << i)
            ]
            return {
                "as_of_seq": self.seq,
                "host_ns": now,
                "signals": signals,
                "raw": self.profile is None,
                "decoder_error": self.decode_error,
                "id_count": len(self.stats),
                "decode_counts": dict(self.classes),
                "last_frame_ns": self.last_ns if self.seq else None,
                "time_source": self.timeline.source or "unknown",
                "mirror_mismatch": self.mismatch,
                "heartbeat": {
                    "value": self.beat,
                    "repeated": self.repeats,
                    "discontinuities": self.jumps,
                    "progress_age_ms": None if self.changed is None else (now - self.changed) / 1e6,
                },
                "last_fault": self.last_fault,
                "last_fault_bits": faults,
                "events": list(self.events),
            }

    def statistics(self, ids=None, frame=None, limit=4096):
        validate_selector(ids, frame)
        with self.lock:
            seq = self.seq
            source = "mixed" if len(self.sources) > 1 else next(iter(self.sources), "unknown")
            data = {}
            omitted = self.omitted
            for k, v in self.stats.items():
                if matches(v.latest, ids, frame):
                    if len(data) < limit:
                        data[k] = v.freeze()
                    else:
                        omitted += v.count
        return {
            "as_of_seq": seq,
            "intervals": {k: interval_result(v) for k, v in data.items()},
            "time_source": source,
            "unclassified": omitted,
            "statistics_complete": not omitted and all(not v[-2] for v in data.values()),
        }

    def read_since(
        self,
        kind,
        after_seq=None,
        through_seq=None,
        seconds=10,
        signals=None,
        limit=512,
        now=None,
        ids=None,
        frame=None,
        raw=False,
        by_seq=False,
    ):
        if any(
            n is not None and (type(n) is not int or n < 0) for n in (after_seq, through_seq, now)
        ):
            raise MonitorError("无效的窗口边界")
        if not 0 < seconds <= 60 or type(limit) is not int or not 1 <= limit <= 512:
            raise MonitorError("窗口或页长超限")
        validate_selector(ids, frame)
        if signals and (not self.profile or set(signals) - self.profile.meta.keys()):
            raise MonitorError("未知信号")
        buf = self.raw if kind == "frames" else self.history
        with self.lock:
            now = time.monotonic_ns() if now is None else now
            cutoff = -1 if by_seq else now - int(seconds * 1e9)
            end = self.seq if through_seq is None else min(through_seq, self.seq)
            oldest = buf[0][0] if buf else self.seq + 1
            cursor = oldest - 1 if after_seq is None else after_seq
            gap = (
                [cursor + 1, min(end, oldest - 1)] if cursor + 1 < oldest and cursor < end else None
            )
            # 按序号与时窗二分定位，分页只复制当前窗口。
            lo, hi = 0, len(buf)
            while lo < hi:
                mid = (lo + hi) // 2
                if buf[mid][0] <= cursor or buf[mid][1] < cutoff:
                    lo = mid + 1
                else:
                    hi = mid
            if (
                kind == "frames"
                and after_seq is not None
                and lo
                and buf[lo - 1][0] > cursor
                and not gap
                and cursor < end
            ):
                gap = [cursor + 1, min(end, buf[lo - 1][0])]
            rows = []
            for i in range(lo, min(lo + limit, len(buf))):
                if buf[i][0] > end:
                    break
                rows.append(buf[i])
            nxt = rows[-1][0] if len(rows) == limit else end
            truncated = bool(
                buf and buf[0][1] > cutoff and oldest > self.first and after_seq is None
            )
            if (
                kind == "frames"
                and by_seq
                and cursor < end
                and not gap
                and (not rows or (nxt == end and rows[-1][0] < end))
            ):
                gap = [rows[-1][0] + 1 if rows else cursor + 1, end]
            tick = self.tick_ns
        if kind == "frames":
            data = []
            prior = cursor if after_seq is not None or not rows else rows[0][0] - 1
            for seq, ns, f, values, status, seg, source in rows:
                if seq > prior + 1 and not gap and (by_seq or prior >= oldest):
                    gap = [prior + 1, seq - 1]
                prior = seq
                if matches(f, ids, frame):
                    data.append(
                        dict(
                            f.json(),
                            decoded=None if raw else values,
                            decode_status=(
                                "not_requested" if raw and status != "malformed" else status
                            ),
                            segment=seg,
                            time_source=source,
                        )
                    )
        else:
            data = []
            for seq, ns, values, seg in rows:
                selected = {k: v[0] for k, v in values.items() if not signals or k in signals}
                if selected:
                    data.append([seq, ns, selected, seg])
        return {
            "oldest_seq": oldest,
            "tick_ns": tick,
            "through_seq": end,
            "next_after_seq": nxt,
            "as_of_ns": now,
            "gap": gap,
            "truncated": truncated,
            "rows": data,
        }
