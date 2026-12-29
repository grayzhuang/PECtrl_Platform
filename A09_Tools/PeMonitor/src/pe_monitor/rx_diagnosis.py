"""只解释已发生的主机超限。原检查器决定阈值、周期和主结论。"""

import hashlib
import json


def brief(diagnosis):
    """轮索引只带常量大小的信息，原帧和规则细节保存在轮目录。"""
    return {
        k: diagnosis[k]
        for k in (
            "version",
            "status",
            "violations",
            "intervals",
            "first",
            "longest",
            "trace_status",
            "file",
        )
    }


class RxDiagnosis:
    """在同刻帧全部到达后发布区间。每个目标只保留一个设备时标快照。"""

    def __init__(self, specs, window, directory, complete, trace=None):
        self.specs = specs
        self.rank = {name: i for i, name in enumerate(specs)}
        self.enabled = any("max_silence_ns" in rule for _, _, rule in specs.values())
        self.window = window
        self.path = directory / "rx-gaps.jsonl"
        self.tmp = self.path.with_suffix(".jsonl.tmp")
        self.trace = trace
        self.out = None
        self.hash = hashlib.sha256()
        self.first = self.longest = None
        self.intervals = self.violations = 0
        self.pending = {}
        self.devices = {}
        self.left_ns = self.left_last = self.right_ns = self.right_first = None
        self.right_count = 0
        self.failure = None
        a, b = window["start_ns"], window["end_ns"]
        if not complete:
            self.failure = ("INCOMPLETE", window["gap"])
        elif type(a) is not int or type(b) is not int or a > b:
            self.failure = ("UNKNOWN_WINDOW", None)

    def __enter__(self):
        if self.enabled and not self.failure:
            self.out = self.tmp.open("xb")
        return self

    def __exit__(self, *args):
        if self.out is not None:
            self.out.close()
            self.tmp.unlink(missing_ok=True)

    def observe_frame(self, f):
        """在筛选目标之前推进原始时标组，其他 ID 也参与静默范围判断。"""
        if self.failure:
            return
        start = self.window["start_ns"] if self.right_ns is None else self.right_ns
        if type(f.ns) is not int or not start <= f.ns <= self.window["end_ns"]:
            self.failure = ("INVALID_TIME", f.seq)
            return
        if self.right_ns != f.ns:
            if self.pending:
                self.close_group()
            self.left_ns = self.right_ns
            self.left_last = f.seq - 1 if self.right_count else None
            self.right_ns, self.right_first, self.right_count = f.ns, f.seq, 0
        self.right_count += 1

    def observe_target(self, f, clock, targets, facts, malformed):
        """同帧规则全部结束后再关联，避免书写顺序决定周期证据。"""
        if self.failure:
            return
        key = targets[0][0]
        if malformed:
            if any("max_silence_ns" in state.rule for _, state in targets):
                self.failure = ("MALFORMED_FRAME", f.seq)
            return
        previous = self.devices.get(key)
        valid = clock.source == "device" and type(clock.tick) is int and clock.tick > 0
        for name, state in targets:
            if "max_silence_ns" not in state.rule or name not in facts:
                continue
            gap = facts[name]
            dt, reason = None, "NO_PAIR"
            if gap[2] is not None:
                if not valid or not previous or previous[0] != gap[2]:
                    reason = "DEVICE_TIME_UNAVAILABLE"
                elif previous[1] != clock.segment:
                    reason = "SEGMENT_BREAK"
                else:
                    dt, reason = clock.clock - previous[2], None
            periods = {n: facts.get(n) for n, s in targets if "expected_ns" in s.rule}
            self.add_hit(name, gap, dt, reason, periods)
        self.devices[key] = (f.seq, clock.segment, clock.clock) if valid else None

    def add_hit(self, name, gap, device_ns=None, reason="NO_PAIR", periods=None):
        if self.failure:
            return
        left, right, prev, seq = gap
        edge = "LEADING" if prev is None else "TRAILING" if seq is None else "BETWEEN"
        # 终点上恰有帧时，尾段与该时刻的其他事件一起按计划顺序发布。
        if seq is None and self.pending and next(iter(self.pending))[2] != right:
            self.close_group()
        limit = self.specs[name][2]["max_silence_ns"]
        if periods is None:
            target = self.specs[name][1]
            periods = {
                n: None
                for n, (kind, key, _) in self.specs.items()
                if kind == "period" and key == target
            }
        hit = dict(
            rule=name,
            previous_seq=prev,
            seq=seq,
            limit_ns=limit,
            deadline_ns=left + limit,
            device_ns=device_ns,
            periods=[
                dict(
                    rule=n,
                    state="UNKNOWN" if value is None else "IN_RANGE" if value else "OUT_OF_RANGE",
                )
                for n, value in periods.items()
            ],
        )
        if reason:
            hit["device_reason"] = reason
        self.pending.setdefault((edge, left, right), []).append(hit)

    def close_group(self):
        """相同左右端合并，其他区间即使重叠也独立编号。"""

        def order(item):
            return min(self.rank[h["rule"]] for h in item[1])

        for (edge, left, right), hits in sorted(self.pending.items(), key=order):
            hits.sort(key=lambda h: self.rank[h["rule"]])
            self.intervals += 1
            self.violations += len(hits)
            for h in hits:
                ref = dict(
                    line=self.intervals,
                    rule=h["rule"],
                    gap_ns=right - left,
                    deadline_ns=h["deadline_ns"],
                    previous_seq=h["previous_seq"],
                    seq=h["seq"],
                )
                priority = (h["deadline_ns"], self.rank[h["rule"]])
                if self.first is None or priority < self.first[0]:
                    self.first = (priority, ref)
                key = (left - right, *priority)
                if self.longest is None or key < self.longest[0]:
                    self.longest = (key, ref)
            adjacent = edge == "BETWEEN" and left == self.left_ns
            if edge == "LEADING":
                other = self.left_ns is not None and self.left_ns > left
            elif edge == "TRAILING":
                # 尾段取开区间。若最后一组正好位于录制终点，只看其上一组。
                prior = self.left_ns if self.right_ns == right else self.right_ns
                other = prior is not None and prior > left
            else:
                other = not adjacent
            timing = None
            if adjacent and self.trace:
                timing = self.trace.match_returns(self.left_last, self.right_first)
            event = dict(
                edge=edge,
                left_ns=left,
                right_ns=right,
                gap_ns=right - left,
                traffic="OTHER_TRAFFIC" if other else "NO_INTERVENING_FRAME",
                left_last_seq=self.left_last if adjacent else None,
                right_first_seq=self.right_first if adjacent else None,
                right_same_host_frames=self.right_count if edge != "TRAILING" else None,
                hits=hits,
                receive_timing=timing,
            )
            line = (json.dumps(event, allow_nan=False, separators=(",", ":")) + "\n").encode()
            self.out.write(line)
            self.hash.update(line)
        self.pending.clear()

    def finish(self, checks):
        result = dict(
            version=1,
            status="NOT_REQUESTED",
            violations=None,
            intervals=None,
            first=None,
            longest=None,
            file=None,
            trace_status="NOT_REQUESTED",
        )
        if not self.enabled:
            return result
        result["absent"] = [k for k, c in checks.items() if c["reason"] == "TARGET_ABSENT"]
        result["rules"] = {
            name: dict(selector=c["selector"], timebase=c["timebase"], reason=c["reason"])
            for name, c in checks.items()
            if c["operation"] in ("check.period", "check.presence")
        }
        if self.failure:
            result.update(status="UNAVAILABLE", reason=self.failure[0], invalid_seq=self.failure[1])
            return result
        self.close_group()
        self.out.close()
        self.tmp.replace(self.path)
        result.update(
            status="COMPLETE",
            intervals=self.intervals,
            violations=self.violations,
            first=self.first[1] if self.first else None,
            longest=self.longest[1] if self.longest else None,
            file=f"{self.path.parent.name}/{self.path.name}",
            sha256=self.hash.hexdigest(),
        )
        return result


class TraceReader:
    """先验证整份旁证，再顺序匹配原帧。缓存上限与生产端相同。"""

    def __init__(self):
        self.info = dict(status="INVALID")
        self.rows = iter(())
        self.previous = self.current = None

    def match_returns(self, left, right):
        """同一返回内的两帧不能消耗下一个间隔所需的右端证据。"""
        if left + 1 != right or self.info["status"] not in ("COMPLETE", "TRUNCATED"):
            return None
        while self.current is None or self.current[0] < right:
            self.previous, self.current = self.current, next(self.rows, None)
            if self.current is None:
                return None
        prev = self.previous
        if self.current[0] != right or prev is None or prev[0] + prev[1] - 1 != left:
            return None
        _, count, enter, end, calls, total, maximum = self.current
        return dict(
            return_gap_ns=end - prev[3],
            receive_ns=end - enter,
            empty_total_ns=total,
            empty_max_ns=maximum,
            empty_calls=calls,
            outside_ns=enter - prev[3] - total,
            return_frames=count,
        )


def read_trace(directory, meta, source_sha256, expected=None):
    """路径只由原库目录决定。损坏、错换或缺尾不能用部分读取结果解释时间。"""
    from math import isfinite
    from struct import error as StructError
    from .storage.rx_trace import CAPACITY, FILENAME, FIELDS, ROW
    from .tx import _object
    from .config import MonitorError

    reader = TraceReader()
    path = directory / FILENAME
    digest = hashlib.sha256()

    def require(ok):
        if not ok:
            raise ValueError("计时身份、顺序、时长或摘要不符")

    def integers(item, keys):
        vals = tuple(item[k] for k in keys)
        require(all(type(n) is int and 0 <= n < 2**64 for n in vals))
        return vals

    def check_empty(calls, total, maximum, available):
        require(maximum <= total <= available and total <= calls * maximum)

    try:
        require(
            meta.get("rx_trace") is True
            and source_sha256
            and path.resolve().parent == directory.resolve()
        )
        buf = bytearray()
        prior = empty = 0
        seq = meta["start_seq"]
        with path.open("rb") as file:

            def read():
                line = file.readline(4097)
                require(len(line) <= 4096 and line.endswith(b"\n"))
                digest.update(line)
                value = json.loads(line, object_pairs_hook=_object)
                require(isinstance(value, dict))
                return value

            h = read()
            require(
                h["kind"] == "rx_trace"
                and type(h["version"]) is int
                and h["version"] == 1
                and type(h["capacity"]) is int
                and h["capacity"] == CAPACITY
                and h["source_sha256"] == source_sha256
                and h["service_version"] == meta["version"]
                and h["tool_version"] == meta["version"]
            )
            require(
                all(
                    h[k] == meta[k] and type(h[k]) is type(meta[k])
                    for k in ("record_id", "session_id", "start_seq", "end_seq")
                )
            )
            clock = h["clock"]
            require(
                isinstance(h["python"], str)
                and isinstance(clock["implementation"], str)
                and type(clock["resolution_s"]) in (int, float)
                and isfinite(clock["resolution_s"])
                and clock["resolution_s"] > 0
            )
            row_count = 0
            while True:
                item = read()
                if item.get("kind") == "end":
                    break
                require(row_count < CAPACITY and len(item) == len(FIELDS))
                values = integers(item, FIELDS)
                first, count, enter, end, calls, total, maximum = values
                require(first == seq and count > 0 and prior <= enter <= end)
                check_empty(calls, total, maximum, enter - prior)
                buf.extend(ROW.pack(*values))
                row_count += 1
                empty += calls
                prior = end
                seq += count
            require(not file.read(1))
        n, elapsed, omitted, calls, total, maximum = integers(
            item,
            (
                "rows",
                "elapsed_ns",
                "omitted",
                "tail_empty_calls",
                "tail_empty_total_ns",
                "tail_empty_max_ns",
            ),
        )
        require(n == row_count and prior <= elapsed)
        check_empty(calls, total, maximum, elapsed - prior)
        if omitted:
            require(
                n == CAPACITY
                and type(item["first_omitted_seq"]) is int
                and seq == item["first_omitted_seq"]
                and seq + omitted <= meta["end_seq"] + 1
            )
        else:
            require(seq == meta["end_seq"] + 1 and item["first_omitted_seq"] is None)
        sha = digest.hexdigest()
        require(expected is None or expected == sha)
        reader.info = dict(
            status="TRUNCATED" if omitted else "COMPLETE",
            version=1,
            clock=clock,
            python=h["python"],
            sha256=sha,
            empty_calls=empty + calls if not omitted else None,
            rows=n,
            elapsed_ns=elapsed,
            omitted=omitted,
            first_omitted_seq=item["first_omitted_seq"],
            tail_empty_calls=calls,
            tail_empty_total_ns=total,
            tail_empty_max_ns=maximum,
        )
        reader.rows = ROW.iter_unpack(buf)
    except (
        OSError,
        ValueError,
        TypeError,
        KeyError,
        OverflowError,
        RecursionError,
        StructError,
        MonitorError,
    ) as exc:
        reader.info["error"] = str(exc)
    return reader
