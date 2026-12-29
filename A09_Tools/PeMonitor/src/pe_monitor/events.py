"""从封存原库定位事件。窗口仅用于诊断，不改变规则的观测区间。"""

import json

from .checks import duration_ns, target
from .config import MonitorError
from .experiment import envelope, local, new_dir, outcome, write_result
from .protocol import classify
from .storage.reader import Capture
from .tx import integer


def event_anchor(db, checks, reply, action):
    """优先保留明确的反例。静默与超时只有截止时刻，没有伪造的应答序号。"""
    candidates = []

    def add(label, seq=None, ns=None, previous=None):
        if seq is not None:
            f = next(db.read_frames(from_seq=seq, to_seq=seq), None)
            ns = f.ns if f else None
        candidates.append(dict(label=label, seq=seq, ns=ns, previous_seq=previous))

    if action:
        seq = reply.get("seq") or (reply.get("rx") or {}).get("seq")
        if seq:
            add(reply["reason"], seq)
        elif reply.get("reason") == "NO_RESPONSE_IN_WINDOW":
            add(reply["reason"], ns=reply["tx"]["call_ns"] + action.window)
        if candidates and (reply.get("tx") or {}).get("call_ns") is not None:
            candidates[0]["deadline_ns"] = reply["tx"]["call_ns"] + action.window
    else:
        for name, result in checks.items():
            issue = result["first_violation"]
            if issue is None:
                continue
            if "gap_ns" in issue:
                add(
                    name,
                    ns=issue["start_ns"] + result["rule"]["max_silence_ns"],
                    previous=issue.get("previous_seq"),
                )
            elif "seq" in issue:
                add(name, issue["seq"], previous=issue.get("previous_seq"))
            elif result["operation"] == "check.presence":
                add(name, ns=db.info.get("end_ns"))
    if not candidates:
        return None
    if any(type(a["ns"]) is not int for a in candidates):
        return dict(candidates[0], uncertain=True)
    return min(candidates, key=lambda v: (v["ns"], v["seq"] is None, v["seq"] or 0))


def find_anchor(db, a):
    """报告可能命中前遇到的不可判样本，避免错把后一帧当作首次命中。"""
    if a.seq is not None:
        f = next(db.read_frames(from_seq=a.seq, to_seq=a.seq), None)
        return (dict(label="seq", seq=f.seq, ns=f.ns) if f else None), None
    unknown = None
    for f in db.read_frames(from_seq=1):
        if (
            f.channel != db.info.get("channel")
            or f.can_id != a.id
            or bool(f.extended) != a.frame.startswith("ext")
            or bool(f.remote) != a.frame.endswith("rtr")
        ):
            continue
        if classify(f, None)[0] == "malformed" or (a.byte is not None and len(f.data) <= a.byte):
            unknown = unknown or f.seq
            continue
        if a.byte is None or f.data[a.byte] & a.mask == a.value:
            return dict(label="match", seq=f.seq, ns=f.ns), unknown
    return None, unknown


def write_window(db, root, anchor, context, unknown=None):
    """按序号验证整库主机时标，再流式导出闭区间内所有原帧。"""
    start, end = db.info.get("start_ns"), db.info.get("end_ns")
    integrity = db.integrity()
    info = dict(
        anchor=anchor,
        first_unknown_seq=unknown,
        source_sha256=db.source_digest(),
        record_id=db.info.get("record_id"),
        session_id=db.info.get("session_id"),
        **integrity,
    )

    def finish(code, reason):
        value = outcome(code, reason, complete=code == 0, **info)
        if not code:
            value["result"] = "LOCATED"
        write_result(root / "event.json", value)
        return value

    if not integrity["record_complete"]:
        return finish(6, "INCOMPLETE")
    if unknown is not None:
        return finish(10, "FIRST_MATCH_UNKNOWN")
    if anchor is None:
        return finish(4, "NO_MATCH")
    ns = anchor["ns"]
    if (
        anchor.get("uncertain")
        or not all(type(x) is int for x in (start, end, ns))
        or not start <= ns <= end
    ):
        return finish(10, "UNKNOWN_WINDOW")
    prev = start
    for f in db.read_frames(from_seq=1):
        if type(f.ns) is not int or not prev <= f.ns <= end:
            info["invalid_seq"] = f.seq
            return finish(10, "INVALID_TIME")
        prev = f.ns
    lo, hi = ns - context["before_ns"], ns + context["after_ns"]
    left, right = max(start, lo), min(end, hi)
    info.update(
        requested_start_ns=lo,
        requested_end_ns=hi,
        start_ns=left,
        end_ns=right,
        missing_before_ns=left - lo,
        missing_after_ns=hi - right,
        frames=0,
        first_seq=None,
        last_seq=None,
    )
    tmp = root / "frames.jsonl.tmp"
    with tmp.open("x", encoding="utf-8") as dest:
        for f in db.read_frames(from_seq=1):
            if f.ns > right:
                break
            if f.ns < left:
                continue
            row = dict(
                f.json(),
                offset_ns=f.ns - ns,
                extended=bool(f.extended),
                remote=bool(f.remote),
                valid=bool(f.valid),
            )
            dest.write(json.dumps(row, allow_nan=False) + "\n")
            info["frames"] += 1
            info["first_seq"] = info["first_seq"] or f.seq
            info["last_seq"] = f.seq
    tmp.replace(root / "frames.jsonl")
    if left != lo or right != hi:
        return finish(10, "WINDOW_CLIPPED")
    return finish(0, "LOCATED")


def locate(a):
    mask = any(v is not None for v in (a.byte, a.mask, a.value))
    if a.seq is not None:
        integer(a.seq, 1, 2**63 - 1)
        if a.frame or mask:
            raise MonitorError("序号不能与报文条件共用")
    else:
        target(a.id, a.frame)
        if mask:
            integer(a.mask, 1, 255)
            integer(a.value, 0, 255)
            integer(a.byte, 0, 7)
            if a.value & ~a.mask or a.frame.endswith("rtr"):
                raise MonitorError("掩码、期望值或帧型无效")
    context = dict(
        before_ns=duration_ns(a.before_ms, "ms", zero=True),
        after_ns=duration_ns(a.after_ms, "ms", zero=True),
    )
    with Capture.open(local(a.file), view="raw") as db:
        out = new_dir(a.output)
        anchor, unknown = find_anchor(db, a)
        result = dict(envelope("locate"), **write_window(db, out, anchor, context, unknown))
        write_result(out / "summary.json", result)
        return result
