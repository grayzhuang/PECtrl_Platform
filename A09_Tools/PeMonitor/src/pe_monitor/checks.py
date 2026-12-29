"""命令行与 Python 共用的只读规则。时间量只在入口从十进制毫秒换算。"""

from decimal import Decimal, InvalidOperation

from .analysis import frame_type, validate_selector
from .config import MonitorError
from .protocol import classify

OPTIONS = {
    "presence": ("max_silence_ms",),
    "length": ("dlc",),
    "period": ("expected_ms", "tolerance_ms", "min_intervals"),
    "counter": ("byte", "step", "modulus"),
}


def duration_ns(value, unit="s", *, zero=False):
    """禁止非有限时长和隐式舍入。整数运算避免 Decimal 上下文精度截断。"""
    try:
        d = Decimal(str(value))
    except InvalidOperation:
        raise MonitorError("时间参数无效") from None
    scale = 1000000 if unit == "ms" else 1000000000
    # 与服务定时记录的 10^8 s 上限一致。
    if not d.is_finite() or d < 0 or (not zero and not d) or d >= 10**17 // scale:
        raise MonitorError(f"时间范围无效 ({unit})")
    if not d:
        return 0
    if d.adjusted() < (-6 if unit == "ms" else -9):
        raise MonitorError("时间必须精确到整数 ns")
    num, den = d.as_integer_ratio()
    n, rem = divmod(num * scale, den)
    if rem:
        raise MonitorError("时间必须精确到整数 ns")
    return n


def target(can_id, frame):
    validate_selector([can_id], frame)
    if not frame or (frame.startswith("std") and can_id > 0x7FF):
        raise MonitorError("请指定帧型和对应范围内的 ID")
    return {"can_id": can_id, "frame": frame}


def make_rule(kind, can_id, frame, **options):
    key = target(can_id, frame)
    if kind not in OPTIONS or options.keys() - set(OPTIONS[kind]):
        raise MonitorError("检查类别或参数不匹配")

    def integer(name, low, high, default=None):
        value = options.get(name, default)
        if type(value) is not int or not low <= value <= high:
            raise MonitorError(f"{name} 需要 {low}～{high} 的整数")
        return value

    if kind == "presence":
        rule = {}
        if "max_silence_ms" in options:
            rule["max_silence_ns"] = duration_ns(options["max_silence_ms"], "ms")
    elif kind == "length":
        rule = {"dlc": integer("dlc", 0, 8)}
    elif kind == "period":
        expected = duration_ns(options.get("expected_ms"), "ms")
        tolerance = duration_ns(options.get("tolerance_ms"), "ms", zero=True)
        if tolerance >= expected:
            raise MonitorError("容差必须小于期望周期")
        rule = dict(
            expected_ns=expected,
            tolerance_ns=tolerance,
            min_intervals=integer("min_intervals", 1, 2**63 - 1, 2),
        )
    else:
        if frame.endswith("rtr"):
            raise MonitorError("远程帧没有计数器载荷")
        modulus = integer("modulus", 2, 256)
        rule = dict(
            byte=integer("byte", 0, 7), modulus=modulus, step=integer("step", 1, modulus - 1)
        )
    return kind, key, rule


def sample(f):
    return dict(seq=f.seq, dlc=f.dlc, data=f.data.hex(" ").upper())


def match_wait(rows, selector, expiry, signal_id=None):
    previous = None
    for f, clock, row in rows:
        if expiry is None:
            if f.can_id == selector["can_id"] and frame_type(f) == selector["frame"]:
                return dict(f.json(), frame=frame_type(f))
            continue
        value = (row.get("decoded") or {}).get(selector["signal"])
        if value is None:
            if (
                f.can_id == signal_id
                and not f.extended
                and not f.remote
                and row.get("decode_status") in ("length_mismatch", "malformed", "decode_error")
            ):
                previous = None
            continue
        v, q = value
        if q != "Valid" or v is None:
            previous = None
            continue
        if previous:
            old, prior, segment = previous
            if segment == clock.segment and f.ns - prior.ns < expiry and v != old:
                return dict(f.json(), value=v, previous=old, previous_seq=prior.seq)
        previous = v, f, clock.segment
    return None


class Check:
    """每次调用独占状态。仅保存相邻可比样本和首个反例。"""

    def __init__(self, kind, rule):
        self.rule = rule
        self.counts = dict(scanned=0, matched=0, violations=0)
        if kind == "counter":
            self.counts.update(increments=0, wraps=0, repeats=0, jumps=0, outside=0)
        if kind in ("period", "counter"):
            self.counts["intervals"] = 0
        self.issue = self.reason = self.insufficient = self.previous = None
        self.metrics = {}
        self.observe = getattr(self, kind)

    def violate(self, reason, f=None, **details):
        self.counts["violations"] += 1
        if self.issue is None:
            self.reason = reason
            self.issue = sample(f) if f is not None else {}
            self.issue.update(details)

    def silence(self, left, right, f=None, previous_seq=None):
        if type(left) is not int or type(right) is not int or right < left:
            self.insufficient = "UNKNOWN_WINDOW"
            return
        gap = right - left
        self.metrics["max_silence_ns"] = max(self.metrics.get("max_silence_ns", 0), gap)
        if gap > self.rule["max_silence_ns"]:
            self.violate(
                "SILENCE_EXCEEDED",
                f,
                previous_seq=previous_seq,
                gap_ns=gap,
                start_ns=left,
                end_ns=right,
            )
            return left, right, previous_seq, f.seq if f else None

    def presence(self, f, clock, window):
        if "max_silence_ns" in self.rule:
            prev = self.previous
            violation = self.silence(
                prev.ns if prev else window.get("start_ns"), f.ns, f, prev.seq if prev else None
            )
            self.previous = f
            return violation

    def length(self, f, clock, window):
        dist = self.metrics.setdefault("dlc", {})
        dist[str(f.dlc)] = dist.get(str(f.dlc), 0) + 1
        if f.dlc != self.rule["dlc"]:
            self.violate("DLC_MISMATCH", f)

    def period(self, f, clock, window):
        within = None
        if clock.source != "device" or type(clock.tick) is not int or clock.tick <= 0:
            self.insufficient = "DEVICE_TIME_UNAVAILABLE"
            self.previous = None
            return
        if self.previous:
            prev, segment, ns = self.previous
            if segment != clock.segment:
                self.insufficient = "SEGMENT_BREAK"
            else:
                dt = clock.clock - ns
                self.counts["intervals"] += 1
                self.metrics["min_ns"] = min(dt, self.metrics.get("min_ns", dt))
                self.metrics["max_ns"] = max(dt, self.metrics.get("max_ns", dt))
                within = abs(dt - self.rule["expected_ns"]) <= self.rule["tolerance_ns"]
                if not within:
                    self.violate("PERIOD_OUT_OF_RANGE", f, previous_seq=prev.seq, interval_ns=dt)
        self.previous = f, clock.segment, clock.clock
        return within

    def counter(self, f, clock, window):
        i = self.rule["byte"]
        if i >= len(f.data):
            self.insufficient = "BYTE_MISSING"
            self.previous = None
            return
        current, modulus, step = f.data[i], self.rule["modulus"], self.rule["step"]
        if current >= modulus:
            self.violate("COUNTER_OUT_OF_RANGE", f, actual=current)
            self.counts["outside"] += 1
            self.previous = None
            return
        if self.previous:
            prev, segment = self.previous
            if segment != clock.segment:
                self.insufficient = "SEGMENT_BREAK"
            else:
                self.counts["intervals"] += 1
                old = prev.data[i]
                expected = (old + step) % modulus
                if current == expected:
                    self.counts["wraps" if current < old else "increments"] += 1
                else:
                    self.counts["repeats" if old == current else "jumps"] += 1
                    self.violate(
                        "COUNTER_MISMATCH",
                        f,
                        previous_seq=prev.seq,
                        previous=old,
                        expected=expected,
                        actual=current,
                    )
        self.previous = f, clock.segment

    def finish(self, kind, window):
        if not self.counts["matched"]:
            if (
                kind == "presence"
                and type(window.get("start_ns")) is int
                and type(window.get("end_ns")) is int
                and window["end_ns"] > window["start_ns"]
            ):
                self.violate("TARGET_ABSENT")
            else:
                self.insufficient = "NO_SAMPLES"
        elif kind == "presence" and self.previous:
            return self.silence(
                self.previous.ns, window.get("end_ns"), previous_seq=self.previous.seq
            )
        elif kind == "period" and self.counts["intervals"] < self.rule["min_intervals"]:
            self.insufficient = self.insufficient or "TOO_FEW_INTERVALS"
        elif kind == "counter" and not self.counts["intervals"] and not self.issue:
            self.insufficient = self.insufficient or "TOO_FEW_INTERVALS"


def finish_check(info, window, insufficient, issue):
    if window.get("interrupted"):
        return "ERROR", "DEVICE_ERROR", 3
    if info.get("record_complete") is False:
        return "INCONCLUSIVE", "INCOMPLETE", 6
    if window.get("gap") or window.get("truncated"):
        return "INCONCLUSIVE", "INSUFFICIENT_COVERAGE", 10
    if insufficient:
        return "INCONCLUSIVE", insufficient, 10
    if issue:
        return "FAIL", issue, 9
    return "PASS", "WITHIN_RULE", 0


def check_rows(spec, rows, info, window):
    """单条入口保持原返回字段及在线窗口的收尾顺序。"""
    result = check_many({0: spec}, rows, info, window)[0]
    result.pop("timebase")
    return result


def check_many(specs, rows, info, window, *, diagnosis=None):
    """同一时间轴只推进一次，每条规则单独保存相邻样本和结论。"""
    groups = {}
    states = {}
    for name, (kind, key, rule) in specs.items():
        state = Check(kind, rule)
        state.timebase = "host" if kind == "presence" else "unknown" if kind == "period" else None
        states[name] = state
        groups.setdefault((key["can_id"], key["frame"]), []).append((name, state))
    scanned = 0
    for f, clock in rows:
        scanned += 1
        if diagnosis is not None:
            diagnosis.observe_frame(f)
        if info.get("channel") is not None and f.channel != info["channel"]:
            continue
        targets = groups.get((f.can_id, frame_type(f)))
        if not targets:
            continue
        malformed = classify(f, None)[0] == "malformed"
        facts = {} if diagnosis is not None else None
        for name, state in targets:
            state.counts["matched"] += 1
            if malformed:
                state.insufficient = "MALFORMED_FRAME"
                state.metrics.setdefault("first_malformed", sample(f))
                state.previous = None
                continue
            if "expected_ns" in state.rule:
                if state.timebase == "unknown":
                    state.timebase = clock.source
                elif state.timebase != clock.source:
                    state.timebase = "mixed"
            observed = state.observe(f, clock, window)
            if facts is not None and observed is not None:
                facts[name] = observed
        if diagnosis is not None:
            diagnosis.observe_target(f, clock, targets, facts, malformed)
    results = {}
    for name, (kind, key, rule) in specs.items():
        state = states[name]
        state.counts["scanned"] = scanned
        tail = state.finish(kind, window)
        if diagnosis is not None and tail:
            diagnosis.add_hit(name, tail)
        result, reason, code = finish_check(info, window, state.insufficient, state.reason)
        results[name] = dict(
            info,
            result_version=2,
            operation="check." + kind,
            selector=dict(key, channel=info.get("channel")),
            rule=rule,
            window=window,
            counts=state.counts,
            metrics=state.metrics,
            first_violation=state.issue,
            timebase=state.timebase,
            result=result,
            reason=reason,
            exit_code=code,
        )
    return results
