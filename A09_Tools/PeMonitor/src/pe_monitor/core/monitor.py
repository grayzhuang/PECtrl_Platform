"""处理链只按原始顺序更新，客户端游标互不影响。"""

import threading
import time
from collections import Counter, deque
from math import ceil

from ..config import MonitorError


class Intervals:
    def __init__(self):
        self.count = self.segments = self.invalid = 0
        self.periods = Counter()
        self.last = None

    def observe(self, ns, segment):
        self.count += 1
        if self.last is None or self.last[0] != segment or ns < self.last[1]:
            self.segments += 1
        else:
            self.periods[round((ns - self.last[1]) / 1000)] += 1
        self.last = segment, ns

    def result(self):
        total = self.periods.total()
        data = {
            "count": self.count,
            "segments": self.segments,
            "invalid": self.invalid,
            "mean_us": None,
            "max_us": None,
            "p95_us": None,
            "p99_us": None,
        }
        if total:
            data.update(
                mean_us=sum(n * v for n, v in self.periods.items()) / total, max_us=max(self.periods)
            )
            count = 0
            for v, n in sorted(self.periods.items()):
                count += n
                for p in (95, 99):
                    if count >= ceil(total * p / 100) and data[f"p{p}_us"] is None:
                        data[f"p{p}_us"] = v
        return data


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
        self.sources = set()
        self.mismatch = False

    def update(self, batch):
        with self.lock:
            for f in batch:
                if not self.seq:
                    self.first = f.seq
                device = bool(self.tick_ns and f.valid)
                self.sources.add("device" if device else "host")
                clock = f.timestamp * self.tick_ns if device else f.ns
                if (self.seq and f.seq != self.seq + 1) or (
                    self.last_clock and (device != self.last_clock[0] or clock < self.last_clock[1])
                ):
                    self.segment += 1
                    self.events.append((f.seq, f.ns, "时标或序号不连续"))
                    self.beat = self.changed = None
                self.seq, self.last_ns, self.last_clock = f.seq, f.ns, (device, clock)
                tag = f"{'EXT' if f.extended else 'STD'}:{f.can_id:03X}" + (":RTR" if f.remote else "")
                if tag not in self.stats:
                    self.stats[tag] = Intervals()
                stat = self.stats[tag]
                stat.observe(clock, (self.segment, device))
                values = self.profile.decode(f)
                self.raw.append((f.seq, f.ns, f, values))
                if values is None:
                    stat.invalid += 1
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
            if key == fault and v != self.last_fault:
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
            for k, m in self.profile.meta.items():
                ns, v, q = self.latest.get(k, (None, None, "NotSeen"))
                age = (now - ns) / 1e6 if ns is not None else None
                if disconnected:
                    q = "Disconnected"
                elif age is not None and age >= m["expiry_ms"]:
                    q = "Stale"
                signals[k] = {"value": v if q == "Valid" else None, "quality": q, "age_ms": age}
            bits = self.profile.cfg.get("bits", {})
            faults = [
                bits.get(str(i), f"未定义位 {i}") for i in range(32) if (self.last_fault or 0) & (1 << i)
            ]
            return {
                "as_of_seq": self.seq,
                "host_ns": now,
                "signals": signals,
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

    def statistics(self):
        with self.lock:
            return {
                "as_of_seq": self.seq,
                "intervals": {k: s.result() for k, s in self.stats.items()},
                "time_source": "mixed" if len(self.sources) > 1 else next(iter(self.sources), "unknown"),
            }

    def read_since(
        self, kind, after_seq=None, through_seq=None, seconds=10, signals=None, limit=512, now=None
    ):
        if not 0 < seconds <= 60 or not 1 <= limit <= 512:
            raise MonitorError("窗口或页长超限")
        if signals and set(signals) - self.profile.meta.keys():
            raise MonitorError("未知信号")
        buf = self.raw if kind == "frames" else self.history
        with self.lock:
            now = time.monotonic_ns() if now is None else now
            cutoff = now - int(seconds * 1e9)
            end = self.seq if through_seq is None else min(through_seq, self.seq)
            oldest = buf[0][0] if buf else self.seq + 1
            cursor = oldest - 1 if after_seq is None else after_seq
            gap = [cursor + 1, min(end, oldest - 1)] if cursor + 1 < oldest and cursor < end else None
            # 按序号与时窗二分定位，分页只复制当前窗口。
            lo, hi = 0, len(buf)
            while lo < hi:
                mid = (lo + hi) // 2
                if buf[mid][0] <= cursor or buf[mid][1] < cutoff:
                    lo = mid + 1
                else:
                    hi = mid
            rows = []
            for i in range(lo, min(lo + limit, len(buf))):
                if buf[i][0] > end:
                    break
                rows.append(buf[i])
            nxt = rows[-1][0] if len(rows) == limit else end
            truncated = bool(buf and buf[0][1] > cutoff and oldest > self.first)
        if kind == "frames":
            data = [{**frame.json(), "decoded": values} for _, _, frame, values in rows]
        else:
            data = []
            for seq, ns, values, seg in rows:
                selected = {k: v[0] for k, v in values.items() if not signals or k in signals}
                if selected:
                    data.append([seq, ns, selected, seg])
        return {
            "oldest_seq": oldest,
            "through_seq": end,
            "next_after_seq": nxt,
            "as_of_ns": now,
            "gap": gap,
            "truncated": truncated,
            "rows": data,
        }
