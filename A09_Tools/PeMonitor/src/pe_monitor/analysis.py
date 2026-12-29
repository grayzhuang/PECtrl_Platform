"""原始时间轴和窗口统计，完全不依赖 DBC 或设备库。"""

from collections import Counter
from math import ceil

from .config import MonitorError
from .protocol import classify

TYPES = ("std-data", "ext-data", "std-rtr", "ext-rtr")


def frame_type(f):
    return TYPES[int(f.extended) + 2 * int(f.remote)]


def tag(f):
    return f"{'EXT' if f.extended else 'STD'}:{f.can_id:03X}" + (":RTR" if f.remote else "")


def matches(f, ids, kind):
    return (not ids or f.can_id in ids) and (not kind or frame_type(f) == kind)


class Timeline:
    def __init__(self, tick_ns):
        self.tick = tick_ns
        self.seq = self.segment = 0
        self.clock = self.source = None

    def advance(self, f):
        # 旧库可能只保留有效位。缺少计数时不能拿主机间隔判设备周期。
        device = bool(self.tick and f.valid and type(f.timestamp) is int)
        ns = f.timestamp * self.tick if device else f.ns
        source = "device" if device else "host"
        if self.seq and (
            self.seq + 1 != f.seq
            or self.source != source
            or type(ns) is not int
            or type(self.clock) is not int
            or ns < self.clock
        ):
            self.segment += 1
        self.seq, self.clock, self.source = f.seq, ns, source


def summary(hist):
    total = hist.total()
    out = {
        "interval_count": total,
        "mean_us": None,
        "max_us": None,
        "p95_us": None,
        "p99_us": None,
    }
    if total:
        out.update(mean_us=sum(n * v for n, v in hist.items()) / total, max_us=max(hist))
        count = 0
        for v, n in sorted(hist.items()):
            count += n
            for p in (95, 99):
                if count >= ceil(total * p / 100) and out[f"p{p}_us"] is None:
                    out[f"p{p}_us"] = v
    return out


class Intervals:
    def __init__(self):
        self.count = self.segments = self.omitted = 0
        self.periods = {}
        self.last = self.first = self.latest = None
        self.dlc = Counter()
        self.classes = Counter()
        self.issue = None

    def observe(self, f, clock, status, room, profile=None):
        self.first = self.first or f
        self.latest = f
        self.count += 1
        self.classes[status] += 1
        if self.issue is None and status not in ("decoded", "not_requested"):
            self.issue = {
                "seq": f.seq,
                "decode_status": status,
                "dlc": f.dlc,
                "data": f.data.hex(" ").upper(),
            }
            if status == "length_mismatch":
                self.issue["expected_dlc"] = profile.messages[f.can_id].length
        self.dlc[f.dlc] += 1
        new = False
        hist = self.periods.setdefault(clock.source, Counter())
        if self.last is None or self.last[0] != clock.segment:
            self.segments += 1
        else:
            dt = round((clock.clock - self.last[1]) / 1000)
            new = dt not in hist
            if not new or room:
                hist[dt] += 1
            else:
                self.omitted += 1
                new = False
        self.last = (clock.segment, clock.clock)
        return int(new)

    def freeze(self):
        return (
            self.first,
            self.latest,
            self.count,
            self.segments,
            dict(self.dlc),
            dict(self.classes),
            {k: v.copy() for k, v in self.periods.items()},
            self.omitted,
            self.issue,
        )


def interval_result(frozen, details=False):
    a, b, count, segments, dlc, classes, hists, omitted, issue = frozen
    by_source = {k: summary(h) for k, h in hists.items()}
    single = len(hists) == 1
    result = dict(
        channel=a.channel,
        can_id=a.can_id,
        frame=frame_type(a),
        count=count,
        segments=segments,
        first_seq=a.seq,
        last_seq=b.seq,
        first_ns=a.ns,
        last_ns=b.ns,
        dlc=dlc,
        latest=b.data.hex(" ").upper(),
        decode_counts=classes,
        first_issue=issue,
        invalid=count - classes.get("decoded", 0) - classes.get("not_requested", 0),
        omitted_intervals=omitted,
        time_source=next(iter(hists)) if single else "mixed",
        **(next(iter(by_source.values())) if single else summary(Counter())),
    )
    if not single or details:
        result["by_source"] = by_source
    if details:
        for source, hist in hists.items():
            if len(hist) <= 128:
                by_source[source]["histogram_us"] = dict(hist)
    return result


class ByteChanges:
    def __init__(self):
        self.prev = None
        self.values = [set() for _ in range(8)]
        self.flips = [[0] * 8 for _ in range(8)]
        self.changes = [0] * 8
        self.samples = [0] * 8
        self.first_change = [None] * 8

    def observe(self, f, segment):
        if f.remote:
            self.prev = None
            return
        same = self.prev and self.prev[0] == segment and len(self.prev[1]) == f.dlc
        for i, v in enumerate(f.data):
            self.samples[i] += 1
            self.values[i].add(v)
            if same and (mask := self.prev[1][i] ^ v):
                self.changes[i] += 1
                self.first_change[i] = self.first_change[i] or f.seq
                for bit in range(8):
                    self.flips[i][bit] += (mask >> bit) & 1
        self.prev = (segment, f.data)

    def result(self):
        return {
            f"B{i}": {
                "min": min(v),
                "max": max(v),
                "distinct": len(v),
                "samples": self.samples[i],
                "changes": self.changes[i],
                "first_change_seq": self.first_change[i],
                "bit_flips": self.flips[i],
                "change_mask": sum(1 << j for j, n in enumerate(self.flips[i]) if n),
            }
            for i, v in enumerate(self.values)
            if v
        }


def scan(rows, ids=None, frame=None, inspect=False):
    """rows 按扫描序交付，筛选不能割断相邻同 ID 的时间关系。"""
    stats, changes = {}, {}
    counts = Counter()
    scanned = matched = omitted = bins = 0
    first = last = None
    for f, clock in rows:
        scanned += 1
        first = first or f.seq
        last = f.seq
        if not matches(f, ids, frame):
            continue
        matched += 1
        status, _ = classify(f, None)
        counts[status] += 1
        key = (f.channel, tag(f))
        if key not in stats:
            if len(stats) >= 4096:
                omitted += 1
                continue
            stats[key] = Intervals()
            if inspect:
                changes[key] = ByteChanges()
        bins += stats[key].observe(f, clock, status, bins < 65536)
        if inspect:
            if status == "malformed":
                changes[key].prev = None
            else:
                changes[key].observe(f, clock.segment)
    groups = []
    for key, stat in stats.items():
        item = interval_result(stat.freeze(), True)
        if inspect:
            item["bytes"] = changes[key].result()
        groups.append(item)
    return {
        "result_version": 2,
        "operation": "inspect" if inspect else "discover",
        "groups": groups,
        "counts": {"scanned": scanned, "matched": matched, "unclassified": omitted},
        "decode_counts": dict(counts),
        "statistics_complete": not omitted and all(not v.omitted for v in stats.values()),
        "first_seq": first,
        "last_seq": last,
    }


def validate_selector(ids, frame):
    if (
        frame is not None
        and frame not in TYPES
        or ids is not None
        and (
            not isinstance(ids, (list, tuple))
            or any(type(i) is not int or not 0 <= i <= 0x1FFFFFFF for i in ids)
        )
    ):
        raise MonitorError("帧类型或标识符无效")


def select_ids(can_id, ids, frame):
    if can_id is not None:
        if ids is not None:
            raise MonitorError("can_id 和 ids 仅选一项")
        ids = [can_id]
    validate_selector(ids, frame)
    return ids
